package Sram;

import RegFile::*;
import RegIf::*;
import Ecc::*;

function Reg#(t) roReg(t v) =
  interface Reg;
    method t _read = v;
    method Action _write(t x) = noAction;
  endinterface;

function Wire#(t) roWire(t v) =
  interface Wire;
    method t _read = v;
    method Action _write(t x) = noAction;
  endinterface;

typedef struct {
  Bool sync;
  Bool ecc;
} SramCfg;

interface SramEccPins;
  (* always_ready, always_enabled, prefix = "" *)
  method Action inj((* port = "ecc_inj" *) Bit#(2) mode);
  (* always_ready, result = "ecc_sbe" *) method Bool sbe;
  (* always_ready, result = "ecc_dbe" *) method Bool dbe;
endinterface

interface SramIfc#(numeric type aw, numeric type dw, numeric type words);
  interface RegIf#(aw, dw)     regs;
  interface RegTarget#(aw, dw) slow;
  interface SramEccPins        ecc_pins;
endinterface

module mkSram#(SramCfg cfg)(SramIfc#(aw, dw, words))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, TLog#(words), aw),
              Add#(_b, 32, dw), Bits#(Bit#(dw), dw));

  RegFile#(Bit#(TLog#(words)), Bit#(dw)) mem <-
    mkRegFile(0, fromInteger(valueOf(words) - 1));

  RegFile#(Bit#(TLog#(words)), Bit#(7)) parMem = interface RegFile;
    method Action upd(Bit#(TLog#(words)) a, Bit#(7) d) = noAction;
    method Bit#(7) sub(Bit#(TLog#(words)) a) = 0;
  endinterface;
  if (cfg.ecc) parMem <- mkRegFile(0, fromInteger(valueOf(words) - 1));

  Wire#(Bit#(2)) injW <- mkDWire(0);
  Reg#(Bool) sbeR = roReg(False);
  Reg#(Bool) dbeR = roReg(False);
  if (cfg.ecc) begin
    sbeR <- mkReg(False);
    dbeR <- mkReg(False);
  end

  Reg#(Bool)             sBusy = roReg(False);
  Reg#(Bool)             sAns  = roReg(False);
  Reg#(Bit#(dw))         sData = roReg(0);
  Reg#(Bool)             sErr  = roReg(False);
  Reg#(RegReq#(aw, dw))  sQ    = roReg(unpack(0));
  Wire#(Bool)            sTake = roWire(False);
  Wire#(RegReq#(aw, dw)) sR    = roWire(unpack(0));
  if (cfg.sync) begin
    sBusy <- mkReg(False);
    sAns  <- mkReg(False);
    sData <- mkReg(0);
    sErr  <- mkReg(False);
    sQ    <- mkRegU;
    sTake <- mkDWire(False);
    sR    <- mkDWire(unpack(0));
  end

  function Bit#(39) encodeWord(Bit#(32) d, Bit#(2) injMode);
    Bit#(39) cw = eccEncode32(d);
    Bit#(39) mask = (injMode == 2'd2) ? 39'h3 : ((injMode == 2'd1) ? 39'h1 : 39'h0);
    return cw ^ mask;
  endfunction

  rule syncStep (cfg.sync);
    if (sBusy) begin
      Bit#(TLog#(words)) i = truncate(sQ.addr >> 2);
      Bool oob = i > fromInteger(valueOf(words) - 1);
      Bit#(dw) rawOld = oob ? 0 : mem.sub(i);
      match {.dec, .ce, .ue} = (cfg.ecc && !oob)
                               ? eccDecode32({ parMem.sub(i), truncate(rawOld) })
                               : tuple3(truncate(rawOld), False, False);
      Bit#(dw) old = cfg.ecc ? zeroExtend(dec) : rawOld;
      if (sQ.write && !oob) begin
        Bit#(dw) merged = applyStrb(old, sQ.wdata, sQ.wstrb);
        if (cfg.ecc) begin
          Bit#(39) cw = encodeWord(truncate(merged), injW);
          mem.upd(i, zeroExtend(cw[31:0]));
          parMem.upd(i, cw[38:32]);
        end else begin
          mem.upd(i, merged);
        end
      end else if (cfg.ecc && !oob) begin
        sbeR <= ce;
        dbeR <= ue;
      end
      sData <= old;
      sErr  <= oob || (cfg.ecc && !sQ.write && ue);
      sAns  <= True;
      sBusy <= False;
    end else begin
      sAns <= False;
      if (sTake) begin sQ <= sR; sBusy <= True; end
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) r);
      Bit#(TLog#(words)) i = truncate(r.addr >> 2);
      Bool oob = i > fromInteger(valueOf(words) - 1);
      Bit#(dw) rawOld = oob ? 0 : mem.sub(i);
      match {.dec, .ce, .ue} = (cfg.ecc && !oob)
                               ? eccDecode32({ parMem.sub(i), truncate(rawOld) })
                               : tuple3(truncate(rawOld), False, False);
      Bit#(dw) old = cfg.ecc ? zeroExtend(dec) : rawOld;
      if (r.write && !oob && !cfg.sync) begin
        Bit#(dw) merged = applyStrb(old, r.wdata, r.wstrb);
        if (cfg.ecc) begin
          Bit#(39) cw = encodeWord(truncate(merged), injW);
          mem.upd(i, zeroExtend(cw[31:0]));
          parMem.upd(i, cw[38:32]);
        end else begin
          mem.upd(i, merged);
        end
      end else if (cfg.ecc && !oob && !cfg.sync) begin
        sbeR <= ce;
        dbeR <= ue;
      end
      return RegRsp { rdata: cfg.sync ? 0 : old,
                      err: oob || cfg.sync || (cfg.ecc && !r.write && ue) };
    endmethod
  endinterface

  interface RegTarget slow;
    method Action req(Bool valid, RegReq#(aw, dw) r);
      if (cfg.sync && valid && !sBusy && !sAns) begin
        sTake <= True;
        sR    <= r;
      end
    endmethod
    method Bool ready = cfg.sync && !sBusy && !sAns;
    method Bool rspValid = sAns;
    method RegRsp#(dw) rsp = RegRsp { rdata: sData, err: sErr };
  endinterface

  interface SramEccPins ecc_pins;
    method Action inj(Bit#(2) mode);
      injW <= mode;
    endmethod
    method Bool sbe = sbeR;
    method Bool dbe = dbeR;
  endinterface
endmodule

endpackage
