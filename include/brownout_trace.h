#ifndef SYNORING_BROWNOUT_TRACE_H_
#define SYNORING_BROWNOUT_TRACE_H_
#include <stdint.h>

/*
 * Diagnostic: watch PMIC STAT0.VIN_PGOOD at 20 ms and, on a VIN 1->0 edge,
 * burst-sample (SAADC VDD, STAT0, STAT1) every 5 ms for up to 3 s, pushing
 * each triple to the host as Event.log lines:
 *
 *   "bo +<ms>:<vdd_mv>/<stat0>/<stat1> +<ms>:... +<ms>:..."   then   "bo end"
 *
 * Purpose: the board dies within a second of unplugging the charger. The
 * samples that reach the host before the rail collapses show whether VDD
 * sagged (source cannot deliver current) or simply stopped (BATFET/ship
 * mode cut), and whether STAT1.BAT_UVLO was ever asserted. Nothing here
 * reads the read-to-clear FLAG registers, so power_diagnostics history stays
 * intact. The thread starts itself; there is nothing to call.
 *
 * Bench test while the charger stays plugged in (PowerCommand action 100):
 * force PMID_MODE=01 (PMID from BAT even with VIN) for up to 2 s, sample the
 * 3V0 rail every ~0.6 ms, restore PMID_MODE at once if it sags below 2.8 V,
 * and report "pt start/pt +ms/pt end <ok|sag> min=<mv>" over Event.log. A
 * good cell holds the rail; a cell/protection/joint that cannot source the
 * load shows a sag (or the rail collapses; VIN then keeps the PMIC alive but
 * the MCU restarts only after an unplug/replug resets the PMIC).
 */
/* duration 100..60000 ms; action 100 = 2 s, 101 = 10 s, 102 = 30 s. */
int brownout_pmid_test_request(uint32_t duration_ms);

#endif /* SYNORING_BROWNOUT_TRACE_H_ */
