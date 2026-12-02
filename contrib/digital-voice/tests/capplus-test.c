// capplus-test: Capacity Plus channel status messages, as logged from the
// systems here, read
// SPDX-License-Identifier: GPL-3.0-or-later
#include <stdio.h>
#include <string.h>
#include "dmr_capplus.h"

static int bad;
static struct capplus_status parse(char const *hex){
  uint8_t b[10] = {0x3e,0x10};
  for(int i = 0; i < 8; i++)
    sscanf(hex + 2 * i,"%2hhx",&b[2 + i]);
  return capplus_parse(b);
}
static void check(int ok,char const *what){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  bad += !ok;
}
int main(void){
  struct capplus_status s = parse("c300000000000000");
  check(s.rest == 3 && s.whole && s.ncalls == 0,"idle: rest channel 3, no calls");
  s = parse("e100000000000000");
  check(s.rest == 1 && s.ncalls == 0,"idle: rest channel 1");
  s = parse("e420650000000000");
  check(s.rest == 4 && s.ncalls == 1 && s.calls[0].lsn == 3 && s.calls[0].lcn == 2 && s.calls[0].slot == 0
	&& s.calls[0].group && s.calls[0].id == 0x65,"a group call: LSN 3 (LCN 2, TS1), TG 101");
  s = parse("c310640000000000");
  check(s.ncalls == 1 && s.calls[0].lsn == 4 && s.calls[0].lcn == 2 && s.calls[0].slot == 1 && s.calls[0].id == 100,
	"a group call: LSN 4 (LCN 2, TS2), TG 100");
  s = parse("c3000080100fa400");
  check(s.ncalls == 1 && !s.calls[0].group && s.calls[0].lsn == 4 && s.calls[0].id == 4004,
	"a private call: LSN 4, radio 4004");
  s = parse("e400008020177800");
  check(s.ncalls == 1 && !s.calls[0].group && s.calls[0].lsn == 3 && s.calls[0].id == 0x1778,
	"a private call: LSN 3, radio 6008");
  s = parse("c330646500000000");
  check(s.ncalls == 2 && s.calls[0].lsn == 3 && s.calls[0].id == 100 && s.calls[1].lsn == 4 && s.calls[1].id == 101,
	"two group calls: one byte each, in slot order");
  s = parse("c3ff010203040506");
  check(s.ncalls == 6 && s.calls[5].lsn == 6,"more than fit: those whose talkgroup is here");
  printf("capplus tests %s\n",bad ? "FAILED" : "passed");
  return bad != 0;
}
