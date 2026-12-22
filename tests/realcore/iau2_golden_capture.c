/* IAU2 golden vectors: the 64-byte commands native SPDK's lib/nvme/nvme_ns_cmd.c builds for read, write, compare,
 * write zeroes, verify, flush and dataset management, printed as the IAU2_GOLDEN table of tests/realcore/test_iau2_core.c.
 * Reuses nvme_ns_cmd_ut.c whole (its stubs, prepare_for_test() and the nvme_qpair_submit_request() intercept that
 * leaves the request in g_request); only its main is renamed, and the capture runs as one CUnit test (the stubs assert).
 * Captured before the PCIe transport runs, so cid, psdt and the data pointer are still zero (the IAU2 test compares
 * every other byte).
 * Build and run (CUnit image, a ut tree whose lib/nvme equals this checkout's, build CPUs, output in $O):
 *   docker run --rm --network none --user $(id -u):$(id -g) --cpuset-cpus 8-15,24-31 -v $PWD/.build/spdk-host-ut-p16a/src/spdk:/spdk:ro -v $PWD/tests/realcore:/t:ro -v $O:/o realcore-spdk-ut:22.04 bash -c 'L=/spdk/build/lib; cc -std=gnu11 -g -O0 -D_GNU_SOURCE -DSPDK_UNIT_TEST=1 -DDEBUG -pthread -ffunction-sections -I/spdk/include -I/spdk/lib -I/spdk/test -I/spdk/test/unit/lib/nvme /t/iau2_golden_capture.c -o /o/cap -Wl,--gc-sections -Wl,--wrap,calloc -Wl,--wrap,pthread_mutexattr_init -Wl,--wrap,pthread_mutex_init -Wl,--wrap,recvmsg -Wl,--wrap,sendmsg -Wl,--wrap,writev -lcunit $L/libspdk_thread.a $L/libspdk_trace.a $L/libspdk_rpc.a $L/libspdk_jsonrpc.a $L/libspdk_json.a $L/libspdk_util.a $L/libspdk_log.a $L/libspdk_ut.a -Wl,--whole-archive $L/libspdk_ut_mock.a -Wl,--no-whole-archive /spdk/isa-l/.libs/libisal.a /spdk/isa-l-crypto/.libs/libisal_crypto.a -L/spdk/build/libvfio-user/usr/local/lib -lvfio-user -ljson-c -lrt -luuid -lssl -lcrypto -lm -lkeyutils && /o/cap'
 */
#define main nvme_ns_cmd_ut_main
#include "nvme_ns_cmd.c/nvme_ns_cmd_ut.c"
#undef main

#define GC_NSID 5u
#define GC_LBA  0x123456789Aull

static void
dump(const char *what, int rc)
{
	const uint32_t *w = (const uint32_t *)&g_request->cmd;
	int i;

	if (rc != 0 || g_request == NULL) {
		fprintf(stderr, "capture of %s failed rc=%d\n", what, rc);
		exit(1);
	}
	printf("\t/* %s */\n\t{", what);
	for (i = 0; i < 16; i++) {
		printf(" 0x%08x,", w[i]);
	}
	printf(" },\n");
	g_request = NULL;
}

static void
capture(void)
{
	static uint8_t buf[256 * 512];
	struct spdk_nvme_dsm_range r[3] = { { .length = 8, .starting_lba = 1 }, { .length = 8, .starting_lba = 100 },
		{ .length = 1, .starting_lba = 7 } };
	struct spdk_nvme_ns ns;
	struct spdk_nvme_qpair qpair;
	struct spdk_nvme_ctrlr ctrlr;
	const uint32_t fua = SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, lr = SPDK_NVME_IO_FLAGS_LIMITED_RETRY;

	prepare_for_test(&ns, &ctrlr, &qpair, 512, 0, 128 * 1024, 0, false);
	ns.id = GC_NSID;
	printf("/* captured by tests/realcore/iau2_golden_capture.c: nsid %u, lba %#llx, 512 B blocks */\n", GC_NSID,
	       (unsigned long long)GC_LBA);
	dump("read 8 blocks, FUA | limited retry", spdk_nvme_ns_cmd_read(&ns, &qpair, buf, GC_LBA, 8, NULL, NULL, fua | lr));
	dump("write 256 blocks, FUA", spdk_nvme_ns_cmd_write(&ns, &qpair, buf, GC_LBA, 256, NULL, NULL, fua));
	dump("compare 1 block, limited retry", spdk_nvme_ns_cmd_compare(&ns, &qpair, buf, GC_LBA, 1, NULL, NULL, lr));
	dump("write zeroes 65536 blocks, FUA | limited retry",
	     spdk_nvme_ns_cmd_write_zeroes(&ns, &qpair, GC_LBA, 65536, NULL, NULL, fua | lr));
	dump("verify 300 blocks", spdk_nvme_ns_cmd_verify(&ns, &qpair, GC_LBA, 300, NULL, NULL, 0));
	dump("flush", spdk_nvme_ns_cmd_flush(&ns, &qpair, NULL, NULL));
	dump("dataset management 3 ranges, integral read | deallocate",
	     spdk_nvme_ns_cmd_dataset_management(&ns, &qpair, SPDK_NVME_DSM_ATTR_INTEGRAL_READ | SPDK_NVME_DSM_ATTR_DEALLOCATE,
			     r, 3, NULL, NULL));
	cleanup_after_test(&qpair);
}

int
main(void)
{
	CU_pSuite suite;
	unsigned n;

	CU_initialize_registry();
	suite = CU_add_suite("iau2_golden", NULL, NULL);
	CU_ADD_TEST(suite, capture);
	CU_basic_set_mode(CU_BRM_SILENT);
	CU_basic_run_tests();
	n = CU_get_number_of_failures();
	CU_cleanup_registry();
	return n != 0;
}
