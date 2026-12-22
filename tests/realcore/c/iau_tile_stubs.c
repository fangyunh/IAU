/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * IAU-next P4.5 IAU tile host harness: external symbols that spdk/lib/nvme/nvme_pcie_common.c and
 * nvme_iau.c need and that do not depend on SPDK struct layouts (a copy of md_trfree_stubs.c; the
 * admin-queue, qpair-init, disconnect-done and completion-wait stubs it DIEs on are models in
 * iau_tile_harness.c here).  Deliberately includes no SPDK header, so the "must not be called" stubs below
 * can be declared as void(void) without clashing with the real prototypes.  Symbols a correct run never
 * reaches abort loudly; the rest are minimal models (allocation counting, a settable tick clock).
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

#define DIE(n) void n(void); void n(void) { printf("unexpected call " #n "\n"); fflush(stdout); abort(); }
DIE(nvme_ctrlr_disable) DIE(nvme_ctrlr_disable_poll)
DIE(nvme_ctrlr_get_process) DIE(nvme_ctrlr_proc_get_devhandle)
DIE(spdk_fd_group_get_default_event_handler_opts) DIE(spdk_pci_device_get_interrupt_efd_by_index)
DIE(_spdk_trace_record) DIE(spdk_trace_register_description_ext)
DIE(spdk_trace_register_object) DIE(spdk_trace_register_owner_type) DIE(spdk_vtophys)
/* IAU2 (nvme_iau2.c, not linked): nvme_iau.c calls them only with SPDK_IAU2=1, which no case sets */
DIE(nvme_iau2_cfg_check) DIE(nvme_iau2_select_ops) DIE(nvme_iau2_cmd_abort_ext)	/* and kind 3 abort_ext (Task 12b) */

/* layout of struct spdk_log_flag (spdk/log.h): TAILQ_ENTRY, name, enabled */
struct spdk_log_flag {
	void *tqe_next;
	void **tqe_prev;
	const char *name;
	bool enabled;
};
struct spdk_log_flag SPDK_LOG_nvme = { .name = "nvme", .enabled = false };
pid_t g_spdk_nvme_pid;
void *g_trace_file;

/* harness-visible state */
uint64_t g_md_now;		/* spdk_get_ticks() */
long g_md_live_allocs;		/* spdk_zmalloc() minus spdk_free() */

void spdk_trace_add_register_fn(void *reg_fn);
void spdk_trace_add_register_fn(void *reg_fn) { (void)reg_fn; }

uint32_t spdk_u32log2(uint32_t x);
uint32_t
spdk_u32log2(uint32_t x)
{
	return x == 0 ? 0 : 31 - (uint32_t)__builtin_clz(x);
}

void *spdk_zmalloc(size_t size, size_t align, uint64_t *unused, int numa_id, uint32_t flags);
void *
spdk_zmalloc(size_t size, size_t align, uint64_t *unused, int numa_id, uint32_t flags)
{
	void *p = NULL;

	(void)unused;
	(void)numa_id;
	(void)flags;
	if (align < 64) {
		align = 64;
	}
	if (posix_memalign(&p, align, size ? size : 1) != 0) {
		return NULL;
	}
	memset(p, 0, size);
	g_md_live_allocs++;
	return p;
}

void spdk_free(void *buf);
void
spdk_free(void *buf)
{
	if (buf != NULL) {
		g_md_live_allocs--;
		free(buf);
	}
}

/* enum spdk_log_level is passed as an int */
void spdk_log(int level, const char *file, const int line, const char *func, const char *format, ...);
void
spdk_log(int level, const char *file, const int line, const char *func, const char *format, ...)
{
	va_list ap;

	(void)file;
	(void)line;
	(void)func;
	va_start(ap, format);
	fprintf(stderr, "LOG[%d] ", level);
	vfprintf(stderr, format, ap);
	va_end(ap);
}

int32_t spdk_nvme_ctrlr_get_numa_id(void *ctrlr);
int32_t spdk_nvme_ctrlr_get_numa_id(void *ctrlr) { (void)ctrlr; return 0; }
/* IAU-next P3: the namespace the IAU-engine registration (QCFG) names; settable (0 = none active) */
uint32_t g_md_first_ns = 1;
uint32_t spdk_nvme_ctrlr_get_first_active_ns(void *ctrlr);
uint32_t spdk_nvme_ctrlr_get_first_active_ns(void *ctrlr) { (void)ctrlr; return g_md_first_ns; }
/* the active namespace after g_md_first_ns (0 = none: exactly one active namespace) */
uint32_t g_md_next_ns;
uint32_t spdk_nvme_ctrlr_get_next_active_ns(void *ctrlr, uint32_t prev_nsid);
uint32_t
spdk_nvme_ctrlr_get_next_active_ns(void *ctrlr, uint32_t prev_nsid)
{
	(void)ctrlr;
	return prev_nsid == g_md_first_ns ? g_md_next_ns : 0;
}
const char *nvme_qpair_state_string(int state);
const char *nvme_qpair_state_string(int state) { (void)state; return "st"; }
const char *spdk_strerror(int errnum);
const char *spdk_strerror(int errnum) { return strerror(errnum); }
uint64_t spdk_get_ticks(void);
uint64_t spdk_get_ticks(void) { return g_md_now; }
uint64_t spdk_get_ticks_hz(void);
uint64_t spdk_get_ticks_hz(void) { return 1000000000ull; }

#ifndef SPDK_NVME_IO_CYCLE_OFF
/* instrumented build: the per-IO probes are real calls into nvme_qpair.c */
uint64_t nvme_io_cycle_rdtsc(void);
uint64_t nvme_io_cycle_rdtsc(void) { return __builtin_ia32_rdtsc(); }
void nvme_io_cycle_record(void *req);
void nvme_io_cycle_record(void *req) { (void)req; }
#endif
