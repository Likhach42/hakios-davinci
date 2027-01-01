/*
 * RPMh bandwidth votes for the SM7150 video engine (Venus): MM2/MM3 for the core, and the crypto
 * engine's path (CE0/SN11/SN0) that TrustZone's PAS calls need. The same votes old drivers/board/
 * sm7150_rpmh.c sent; here over the generic command-database and RPMh sequencer helpers in
 * bsd/dev/board/soc/.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <stdbool.h>
#include <stdint.h>
#include "board.h"
#include "soc.h"
#include "cmd_db.h"

#define BCM_COMMIT      (1u << 30)
#define BCM_VALID       (1u << 29)
#define BCM_VOTE(x, y)  (BCM_COMMIT | BCM_VALID | (((uint32_t)(x) & 0x3fffu) << 14) | ((uint32_t)(y) & 0x3fffu))

static int
venus_bcm(const char *const *names, unsigned n, uint32_t vote)
{
	uint32_t addresses[4], values[4];
	const char *problem;
	unsigned i;

	if (n == 0 || n > 4 || vote > 0x3fffu) {
		return EINVAL;
	}
	for (i = 0; i < n; i++) {
		const struct cmd_db_header *db = darwin_soc_cmd_db();
		unsigned slave = 0;
		const struct cmd_db_entry *entry;

		entry = darwin_cmd_db_find(db, darwin_board()->rpmh.cmd_db_size, names[i], CMD_DB_BCM, &slave);
		if (entry == NULL) {
			printf("venus: rpmh: no bus clock manager %s\n", names[i]);
			return ENOENT;
		}
		addresses[i] = entry->address;
		values[i] = vote ? BCM_VOTE(vote, vote) : BCM_COMMIT;
	}
	problem = darwin_soc_rpmh_ask(addresses, values, n, false);
	if (!darwin_soc_rpmh_sent(problem)) {
		printf("venus: rpmh: bandwidth vote %u on %s: %s\n", vote, names[0], problem != NULL ? problem : "failed");
		return EIO;
	}
	printf("rpmh: bandwidth vote %u on %s%s%s: ok\n", vote, names[0], n > 1 ? " and " : "", n > 1 ? names[1] : "");
	return 0;
}

int
darwin_rpmh_bcm_votes(const char *const *names, unsigned n, uint32_t vote)
{
	return venus_bcm(names, n, vote);
}

int
darwin_rpmh_crypto_vote_video(uint32_t vote)
{
	static const char *const names[3] = { "CE0", "SN11", "SN0" };

	return venus_bcm(names, 3, vote);
}
