// savable.h: what Verilator 5.041 --savable lacks for the bound SVA of the IAU2 tile (plan Task 23), force-included into every
// Verilated compile of the exh build (-CFLAGS -include). The SVA shadows of iau2_responder_sva.sv (rq, pd, dc, ruq, sl) and
// iau2_ctl_sva.sv (sh_cn) are SystemVerilog queues, the first four of unpacked structs; Verilator serializes neither. A queue
// goes out as its size and its elements; a struct member by member (by name, so no padding byte reaches the state hash).
// A struct added to those SVA files without an overload here fails the exh build (no operator<<), never silently.
#pragma once
#include "verilated.h"
#include "verilated_save.h"

template <typename T, size_t N> VerilatedSerialize &operator<<(VerilatedSerialize &os, VlQueue<T, N> &q)
{
	const uint32_t n = (uint32_t)q.size();
	os << n;
	for (uint32_t i = 0; i < n; i++) {
		os << q.atWrite((int32_t)i);
	}
	return os;
}
template <typename T, size_t N> VerilatedDeserialize &operator>>(VerilatedDeserialize &os, VlQueue<T, N> &q)
{
	uint32_t n = 0;
	os >> n;
	q.clear();
	for (uint32_t i = 0; i < n; i++) {
		T v{};
		os >> v;
		q.push_back(v);
	}
	return os;
}

// one overload pair per struct shape of the SVA, chosen by its member names (Verilator names them __PVT__<field>); each asserts the
// struct's member count, so a field added to an SVA struct breaks the build here instead of leaving the field out of the state
struct ExhAny {
	template <class T> operator T() const;
};
template <class S, class... A> constexpr size_t exh_nmem()  // members of aggregate S: the longest S{v, ...} that compiles
{
	if constexpr (requires { S{A{}..., ExhAny{}}; }) {
		return exh_nmem<S, A..., ExhAny>();
	} else {
		return sizeof...(A);
	}
}
#define EXH_M(f) (void)s.__PVT__##f
#define EXH_W(f) os << s.__PVT__##f;
#define EXH_R(f) os >> s.__PVT__##f;
#define EXH_STRUCT(N, CHECK, WR, RD) \
	template <typename S> auto operator<<(VerilatedSerialize &os, S &s)->decltype(CHECK, os) \
	{ \
		static_assert(exh_nmem<S>() == N, "an SVA struct gained or lost a field: update savable.h"); \
		WR return os; \
	} \
	template <typename S> auto operator>>(VerilatedDeserialize &os, S &s)->decltype(CHECK, os) { RD return os; }
// responder_sva rq_t {tag, nb}
EXH_STRUCT(2, (EXH_M(tag), EXH_M(nb)), EXH_W(tag) EXH_W(nb), EXH_R(tag) EXH_R(nb))
// responder_sva pd_t {a, len, src}
EXH_STRUCT(3, (EXH_M(a), EXH_M(len), EXH_M(src)), EXH_W(a) EXH_W(len) EXH_W(src), EXH_R(a) EXH_R(len) EXH_R(src))
// responder_sva dc_t {sqr, sq, k0, rdy, seq, ru}
EXH_STRUCT(6, (EXH_M(sqr), EXH_M(sq), EXH_M(k0), EXH_M(rdy), EXH_M(seq), EXH_M(ru)),
	   EXH_W(sqr) EXH_W(sq) EXH_W(k0) EXH_W(rdy) EXH_W(seq) EXH_W(ru), EXH_R(sqr) EXH_R(sq) EXH_R(k0) EXH_R(rdy) EXH_R(seq) EXH_R(ru))
// responder_sva ru_t {q, val, seq}
EXH_STRUCT(3, (EXH_M(q), EXH_M(val), EXH_M(seq)), EXH_W(q) EXH_W(val) EXH_W(seq), EXH_R(q) EXH_R(val) EXH_R(seq))
#undef EXH_STRUCT
