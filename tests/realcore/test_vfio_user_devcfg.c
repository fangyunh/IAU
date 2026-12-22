/* Unit test for spdk/lib/nvmf/vfio_user_devcfg.c (no SPDK runtime). Run: bash tests/realcore/run_c_tests.sh devcfg */
#include "vfio_user_devcfg.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static const char *g_env[16][2];
static int g_nenv;

static void env_set(const char *k, const char *v) { g_env[g_nenv][0] = k; g_env[g_nenv][1] = v; g_nenv++; }
static void env_clear(void) { g_nenv = 0; }

static char *
fake_getenv(const char *name)
{
	int i;

	for (i = 0; i < g_nenv; i++) {
		if (strcmp(g_env[i][0], name) == 0) {
			return (char *)g_env[i][1];
		}
	}
	return NULL;
}

int
main(void)
{
	struct devcfg c;
	uint32_t l[8];

	/* (a) controller index = trailing number of the endpoint directory */
	CHECK(devcfg_ctrlr_index("/home/x/.build/run/vfu0") == 0);
	CHECK(devcfg_ctrlr_index("/home/x/.build/run/vfu12") == 12);
	CHECK(devcfg_ctrlr_index("/home/x/.build/run/vfu31/") == 31);
	CHECK(devcfg_ctrlr_index("/home/x/.build/run/vfu") == -1);
	CHECK(devcfg_ctrlr_index("") == -1);
	CHECK(devcfg_ctrlr_index(NULL) == -1);
	CHECK(devcfg_ctrlr_index("/r/vfu12345678901") == -1);

	/* (b) defaults == the pre-P3 fp_load_cfg() defaults */
	env_clear();
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0);
	CHECK(c.fastpath && !c.model_ctrlr && c.lmin_ns == 1000 && c.tmax == 250000 && c.channels == 32);
	CHECK(strcmp(c.overrides, "-") == 0 && c.ctrlr_idx == 0);

	/* (c) global values apply to every controller */
	env_set("IAU_DEV_TMAX", "500000");
	env_set("IAU_DEV_CHANNELS", "64");
	env_set("IAU_DEV_LMIN_NS", "60000");
	CHECK(devcfg_load(&c, 3, fake_getenv) == 0);
	CHECK(c.tmax == 500000 && c.channels == 64 && c.lmin_ns == 60000 && strcmp(c.overrides, "-") == 0);

	/* (d) a per-controller override wins for its controller only */
	env_set("IAU_DEV_TMAX_C2", "51562");
	env_set("IAU_DEV_CHANNELS_C2", "8");
	CHECK(devcfg_load(&c, 2, fake_getenv) == 0);
	CHECK(c.tmax == 51562 && c.channels == 8 && c.lmin_ns == 60000);
	CHECK(strcmp(c.overrides, "TMAX,CHANNELS") == 0);
	CHECK(devcfg_load(&c, 1, fake_getenv) == 0);
	CHECK(c.tmax == 500000 && c.channels == 64 && strcmp(c.overrides, "-") == 0);
	CHECK(devcfg_load(&c, -1, fake_getenv) == 0 && c.tmax == 500000);
	CHECK(devcfg_load(&c, 12, fake_getenv) == 0 && c.tmax == 500000);

	/* (e) the model */
	env_clear();
	env_set("IAU_DEV_MODEL", "ctrlr");
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.model_ctrlr);
	env_clear();
	env_set("IAU_DEV_MODEL", "sq");
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && !c.model_ctrlr);

	/* (f) bad values are errors, not silent defaults */
	{
		static const char *const bad[][2] = {
			{ "IAU_DEV_TMAX", "abc" }, { "IAU_DEV_TMAX", "12x" }, { "IAU_DEV_TMAX", "0" },
			{ "IAU_DEV_TMAX", "-5" }, { "IAU_DEV_CHANNELS", "0" }, { "IAU_DEV_CHANNELS", "65" },
			{ "IAU_DEV_FASTPATH", "2" }, { "IAU_DEV_MODEL", "drive" }, { "IAU_DEV_LMIN_NS_C0", "1e3" },
		};
		size_t i;

		for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
			env_clear();
			env_set(bad[i][0], bad[i][1]);
			CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL);
			CHECK(c.err[0] != '\0');
		}
	}

	/* (g) CPU lists for IAU_ENGINE_CPUS */
	CHECK(devcfg_cpu_list("6,7", l, 8) == 2 && l[0] == 6 && l[1] == 7);
	CHECK(devcfg_cpu_list("6-8", l, 8) == 3 && l[2] == 8);
	CHECK(devcfg_cpu_list("6+22", l, 8) == 2 && l[1] == 22);
	CHECK(devcfg_cpu_list("", l, 8) == 0);
	CHECK(devcfg_cpu_list(NULL, l, 8) == -1);
	CHECK(devcfg_cpu_list("6x", l, 8) == -1);
	CHECK(devcfg_cpu_list("8-6", l, 8) == -1);
	CHECK(devcfg_cpu_list("6,", l, 8) == -1);
	CHECK(devcfg_cpu_list("1,2,3", l, 2) == -1);

	/* (h) no CPU twice: engines and pollers must not share a core */
	CHECK(devcfg_cpu_list("6,6", l, 8) == -1);
	CHECK(devcfg_cpu_list("6+6", l, 8) == -1);
	CHECK(devcfg_cpu_list("6-8,7", l, 8) == -1);
	CHECK(devcfg_cpu_list("6-7,22-23", l, 8) == 4 && l[3] == 23);
	CHECK(devcfg_cpu_list("0,1023", l, 8) == 2 && l[1] == 1023);
	CHECK(devcfg_cpu_list("1024", l, 8) == -1);

	/* (i) index boundary: 9 digits is a controller, 10 is not */
	CHECK(devcfg_ctrlr_index("/r/vfu123456789") == 123456789);
	CHECK(devcfg_ctrlr_index("/r/vfu999999999") == 999999999);
	CHECK(devcfg_ctrlr_index("/r/vfu1234567890") == -1);
	CHECK(devcfg_ctrlr_index("/r/vfu012") == 12);	/* aliasing: the numeric value counts */

	/* (j) more malformed numbers, and the message names the variable actually read */
	{
		static const char *const badnum[] = { "+5", " 5", "5 ", "18446744073709551616", "0x10" };
		size_t i;

		for (i = 0; i < sizeof(badnum) / sizeof(badnum[0]); i++) {
			env_clear();
			env_set("IAU_DEV_TMAX", badnum[i]);
			CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL);
			CHECK(strstr(c.err, "IAU_DEV_TMAX") != NULL);
			CHECK(c.tmax == DEVCFG_DEFAULT_TMAX);	/* a failed key holds its default */
		}
		env_clear();
		env_set("IAU_DEV_TMAX", "18446744073709551615");	/* 2^64 - 1 parses, then the cap */
		CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_TMAX") != NULL);
	}
	env_clear();
	env_set("IAU_DEV_TMAX_C2", "abc");
	CHECK(devcfg_load(&c, 2, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_TMAX_C2=abc") != NULL);
	env_clear();
	env_set("IAU_DEV_CHANNELS_C1", "99");
	CHECK(devcfg_load(&c, 1, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_CHANNELS_C1") != NULL);
	CHECK(c.channels == DEVCFG_DEFAULT_CHANNELS);
	env_clear();
	env_set("IAU_DEV_CHANNELS", "99");
	CHECK(devcfg_load(&c, 1, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_CHANNELS=") != NULL);
	env_clear();
	env_set("IAU_DEV_MODEL", "drive");
	CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_MODEL") != NULL);
	{
		/* a long value truncates after the name, visibly */
		static char longv[300];

		memset(longv, '7', sizeof(longv) - 2);
		longv[sizeof(longv) - 2] = 'x';
		env_clear();
		env_set("IAU_DEV_LMIN_NS_C5", longv);
		CHECK(devcfg_load(&c, 5, fake_getenv) == -EINVAL);
		CHECK(strncmp(c.err, "IAU_DEV_LMIN_NS_C5=777", 22) == 0);
		CHECK(strlen(c.err) == sizeof(c.err) - 1 && strcmp(c.err + sizeof(c.err) - 4, "...") == 0);
	}

	/* (k) the first error is reported (key order FASTPATH, LMIN_NS, TMAX, CHANNELS, MODEL) */
	env_clear();
	env_set("IAU_DEV_MODEL", "drive");
	env_set("IAU_DEV_CHANNELS", "99");
	env_set("IAU_DEV_TMAX", "abc");
	CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL && strncmp(c.err, "IAU_DEV_TMAX=", 13) == 0);
	/* FASTPATH=0 does not excuse an invalid value: still fatal */
	env_clear();
	env_set("IAU_DEV_FASTPATH", "0");
	env_set("IAU_DEV_CHANNELS", "99");
	CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_CHANNELS") != NULL);
	/* success leaves err empty */
	env_clear();
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.err[0] == '\0');

	/* (l) an empty _C<k> falls through to the global value and is no override */
	env_clear();
	env_set("IAU_DEV_TMAX_C0", "");
	env_set("IAU_DEV_TMAX", "7");
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.tmax == 7 && strcmp(c.overrides, "-") == 0);
	env_clear();
	env_set("IAU_DEV_FASTPATH_C1", "0");
	CHECK(devcfg_load(&c, 1, fake_getenv) == 0 && !c.fastpath && strcmp(c.overrides, "FASTPATH") == 0);

	/* (m) caps: LMIN_NS <= 1e9, TMAX 1..1e9 */
	env_clear();
	env_set("IAU_DEV_LMIN_NS", "1000000000");
	env_set("IAU_DEV_TMAX", "1000000000");
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.lmin_ns == DEVCFG_MAX_LMIN_NS && c.tmax == DEVCFG_MAX_TMAX);
	env_clear();
	env_set("IAU_DEV_LMIN_NS", "0");
	CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.lmin_ns == 0);
	env_clear();
	env_set("IAU_DEV_LMIN_NS", "1000000001");
	CHECK(devcfg_load(&c, 0, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_LMIN_NS") != NULL);
	CHECK(c.lmin_ns == DEVCFG_DEFAULT_LMIN_NS);
	env_clear();
	env_set("IAU_DEV_TMAX_C3", "1000000001");
	CHECK(devcfg_load(&c, 3, fake_getenv) == -EINVAL && strstr(c.err, "IAU_DEV_TMAX_C3") != NULL);

	/* (n) the optional typo guard over environ */
	{
		char *ok[] = { "PATH=/bin", "IAU_DEV_FASTPATH=1", "IAU_DEV_LMIN_NS_C0=5", "IAU_DEV_TMAX=5",
			       "IAU_DEV_TMAX_C1=7", "IAU_DEV_CHANNELS_C1=8", "IAU_DEV_MODEL=ctrlr",
			       "IAU_DEV_TRACE=1", "IAU_DEV_TRACE_DIR=/x", "IAU_CQ_BATCH_N=1", "IAU_DEVX=1", NULL };
		char *unk[] = { "IAU_DEV_TMAXX=5", NULL };
		char *c2[] = { "IAU_DEV_TMAX_C2=5", NULL };
		char *mc[] = { "IAU_DEV_MODEL_C0=ctrlr", NULL };
		char *tc[] = { "IAU_DEV_TRACE_DIR_C0=/x", NULL };
		char *cf[] = { "IAU_DEV_CQE_FLUSH=1", NULL };
		char *cfc[] = { "IAU_DEV_CQE_FLUSH_C0=1", NULL };
		char *hk[] = { "IAU_DEV_FAULT_HOLD_EVERY=1", "IAU_DEV_FAULT_HOLD_MS=1500", NULL };	/* Task 16b */
		char *hkc[] = { "IAU_DEV_FAULT_HOLD_EVERY_C0=1", NULL };
		char *lz[] = { "IAU_DEV_TMAX_C05=5", NULL };
		char *nd[] = { "IAU_DEV_TMAX_C=5", NULL };
		char *jk[] = { "IAU_DEV_TMAX_C1x=5", NULL };
		char *d10[] = { "IAU_DEV_TMAX_C1234567890=5", NULL };
		char *d9[] = { "IAU_DEV_TMAX_C123456789=5", NULL };
		char *bare[] = { "IAU_DEV_=1", NULL };
		char *noeq[] = { "IAU_DEV_BOGUS", NULL };
		char *two[] = { "IAU_DEV_TMAX=1", "IAU_DEV_A=1", "IAU_DEV_B=1", NULL };
		char e[128];

		CHECK(devcfg_scan_unknown(ok, 2, e, sizeof(e)) == 0 && e[0] == '\0');
		CHECK(devcfg_scan_unknown(NULL, 2, e, sizeof(e)) == 0);
		CHECK(devcfg_scan_unknown(unk, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_TMAXX") != NULL);
		CHECK(devcfg_scan_unknown(c2, 2, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_TMAX_C2") != NULL);
		CHECK(devcfg_scan_unknown(c2, 3, e, sizeof(e)) == 0);
		CHECK(devcfg_scan_unknown(c2, -1, e, sizeof(e)) == 0);
		CHECK(devcfg_scan_unknown(c2, 0, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(mc, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_MODEL_C0") != NULL);
		CHECK(devcfg_scan_unknown(tc, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(cf, -1, e, sizeof(e)) == 0 && e[0] == '\0');	/* P16 */
		CHECK(devcfg_scan_unknown(cfc, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(hk, -1, e, sizeof(e)) == 0 && e[0] == '\0');	/* process-wide only */
		CHECK(devcfg_scan_unknown(hkc, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(lz, 8, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_TMAX_C05") != NULL);
		CHECK(devcfg_scan_unknown(nd, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(jk, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(d10, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(d9, -1, e, sizeof(e)) == 0);
		CHECK(devcfg_scan_unknown(bare, -1, e, sizeof(e)) == -EINVAL);
		CHECK(devcfg_scan_unknown(noeq, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_BOGUS") != NULL);
		CHECK(devcfg_scan_unknown(two, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_A") != NULL);
		CHECK(devcfg_scan_unknown(two, -1, NULL, 0) == -EINVAL);
	}

	/* IAU-next P4.4 (D19): the mode-0 error knob's keys are per-controller IAU_DEV_* names the typo guard knows
	 * (their values are parsed by vfio_user_iau_tile_bind.c); devcfg_load() still reads only its four keys. */
	{
		char *fk[] = { "IAU_DEV_FAULT_ERR_EVERY=3", "IAU_DEV_FAULT_ERR_SC=130", "IAU_DEV_FAULT_ERR_SCT=0",
			       "IAU_DEV_FAULT_ERR_DNR=1", "IAU_DEV_FAULT_ERR_EVERY_C1=5", "IAU_DEV_FAULT_ERR_SC_C1=6",
			       "IAU_DEV_FAULT_ERR_SCT_C1=1", "IAU_DEV_FAULT_ERR_DNR_C1=0", NULL };
		char *fu[] = { "IAU_DEV_FAULT_ERR=3", NULL };
		char *fx[] = { "IAU_DEV_FAULT_ERR_SCX=3", NULL };
		char *fb[] = { "IAU_DEV_FAULT_ERR_EVERY_C2=3", NULL };
		char e[128];

		CHECK(devcfg_scan_unknown(fk, 2, e, sizeof(e)) == 0 && e[0] == '\0');
		CHECK(devcfg_scan_unknown(fu, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_FAULT_ERR") != NULL);
		CHECK(devcfg_scan_unknown(fx, -1, e, sizeof(e)) == -EINVAL && strstr(e, "IAU_DEV_FAULT_ERR_SCX") != NULL);
		CHECK(devcfg_scan_unknown(fb, 2, e, sizeof(e)) == -EINVAL);
		env_clear();
		env_set("IAU_DEV_FAULT_ERR_EVERY", "junk");	/* not devcfg_load()'s to read */
		env_set("IAU_DEV_FAULT_ERR_SC_C0", "-1");
		CHECK(devcfg_load(&c, 0, fake_getenv) == 0 && c.err[0] == '\0' && strcmp(c.overrides, "-") == 0);
		env_clear();
	}

	if (fails) {
		printf("test_vfio_user_devcfg: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_vfio_user_devcfg: ALL PASS\n");
	return 0;
}
