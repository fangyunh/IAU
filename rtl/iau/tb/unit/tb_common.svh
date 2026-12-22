// Shared unit-tb macros. A tb declares `integer seed, checks;`, starts with `TB_BEGIN and ends with `TB_END(<block>).
// The run seed comes from +seed=<s>; run_unit.sh also passes +verilator+seed+<s>, which seeds $urandom.
`define CHECK(c, m) begin checks = checks + 1; if (!(c)) $fatal(1, "CHECK FAIL %s", m); end
`define TB_BEGIN begin checks = 0; if (!$value$plusargs("seed=%d", seed)) seed = 1; end
`define TB_END(blk) begin if (checks <= 0) $fatal(1, "TB FAIL %s: no checks ran", blk); $display("TB PASS %s seed=%0d checks=%0d", blk, seed, checks); $finish; end
