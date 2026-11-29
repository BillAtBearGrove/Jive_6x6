// Host test for the MotorLink library (two-way link).
#include "Arduino.h"
#include "src/MotorLink/MotorLink.h"
#include <set>
#include <stdarg.h>

unsigned long g_us = 0;
unsigned long millis() { return g_us / 1000UL; }
unsigned long micros() { return g_us; }

static int failures = 0;
static void check(bool ok, const char* fmt, ...) {
  char b[200]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  printf("  %-78s %s\n", b, ok ? "ok" : "FAIL"); if (!ok) failures++;
}
#include <stdarg.h>

static void adv(unsigned long us) { g_us += us; }

int main() {
  FakeSerial A, B;                         // A = master side port, B = slave side port
  A.peer = &B; B.peer = &A; A.capture = B.capture = false;
  MotorLink masterEnd(A, 100), slaveEnd(B, 100);       // each end parses what the other sends
  slaveEnd.setRpmLimit(150.0f);

  printf("== round trip ==\n");
  LinkCommand c = {{75.5f, -30.25f}, {12.5f, 900.0f}, LINK_CMD_CLEAR_FAULT};
  check(masterEnd.sendCommand(c), "command sent");
  adv(5000);
  uint8_t got = slaveEnd.poll();
  check(got == MotorLink::GOT_COMMAND, "slave received a command");
  check(slaveEnd.command().rpm[0] == 75.5f && slaveEnd.command().rpm[1] == -30.25f, "rpm values exact");
  check(slaveEnd.command().budgetA[0] == 12.5f && slaveEnd.command().budgetA[1] == 900.0f && slaveEnd.command().flags == LINK_CMD_CLEAR_FAULT, "budgets and flags exact");
  LinkStatus s = {{3.25f, 17.5f}, LINK_ST_FAULT | LINK_ST_M2 | LINK_ST_LIMITING};
  check(slaveEnd.sendStatus(s), "status sent");
  adv(5000);
  got = masterEnd.poll();
  check(got == MotorLink::GOT_STATUS && masterEnd.status().amps[0] == 3.25f && masterEnd.status().amps[1] == 17.5f &&
        masterEnd.status().flags == (LINK_ST_FAULT | LINK_ST_M2 | LINK_ST_LIMITING), "master received the status exactly");
  check(A.blockEvents == 0 && B.blockEvents == 0, "no blocking");

  printf("\n== resync ==\n");
  const char junk[] = {1, 2, (char)0xA5, 3, (char)0xA5, (char)0xA5, (char)0x5A, 0x77, 9};
  B.in.clear(); A.peer = nullptr;
  for (char ch : junk) B.in.push_back(ch);
  A.peer = &B;
  masterEnd.sendCommand(c); adv(5000);
  check(slaveEnd.poll() == MotorLink::GOT_COMMAND, "frame found after garbage with false sync bytes");
  // drop one byte from the middle of a frame, then a good frame follows
  c.rpm[0] = 40.0f;
  uint8_t partial[10] = {0xA5, 0x5A, 0x01, 17, 0, 0, 0x20, 0x42, 0, 0};
  B.in.clear(); for (uint8_t v : partial) B.in.push_back((char)v);
  masterEnd.sendCommand(c); adv(5000);
  uint8_t r = slaveEnd.poll();
  check(r == 0, "the frame that followed a truncated one is dropped, not mis-parsed");
  masterEnd.sendCommand(c); adv(5000);
  check(slaveEnd.poll() == MotorLink::GOT_COMMAND && slaveEnd.command().rpm[0] == 40.0f, "next whole frame is accepted");

  printf("\n== rejection ==\n");
  uint32_t badBefore = slaveEnd.badPackets();
  LinkCommand big = {{5000.0f, 0.0f}, {5.0f, 5.0f}, 0};
  masterEnd.sendCommand(big); adv(5000);
  check(slaveEnd.poll() == 0 && slaveEnd.command().rpm[0] == 40.0f && slaveEnd.badPackets() == badBefore + 1, "5000 rpm (limit 150) rejected, previous value kept");
  LinkCommand nan = {{NAN, 0.0f}, {5.0f, 5.0f}, 0};
  masterEnd.sendCommand(nan); adv(5000);
  check(slaveEnd.poll() == 0 && slaveEnd.command().rpm[0] == 40.0f, "NaN rejected");
  LinkCommand negB = {{10.0f, 0.0f}, {-1.0f, 5.0f}, 0};
  masterEnd.sendCommand(negB); adv(5000);
  check(slaveEnd.poll() == 0, "negative budget rejected");
  LinkStatus badS = {{500.0f, 1.0f}, 0};
  slaveEnd.sendStatus(badS); adv(5000);
  check(masterEnd.poll() == 0, "status with 500 A (limit 200) rejected");

  printf("\n== timeout ==\n");
  masterEnd.sendCommand(c); adv(5000); slaveEnd.poll();
  check(slaveEnd.linkOk(), "link ok right after a packet");
  adv(90000); check(slaveEnd.linkOk(), "still ok at 95 ms");
  adv(20000); check(!slaveEnd.linkOk(), "down after 100 ms of silence");
  masterEnd.sendCommand(c); adv(5000); slaveEnd.poll();
  check(slaveEnd.linkOk(), "recovers on the next packet");
  { FakeSerial X; MotorLink fresh(X, 100); check(!fresh.linkOk() && !fresh.everReceived(), "a link that never received anything is not ok"); }

  printf("\n== never blocks ==\n");
  {
    FakeSerial P; P.capture = false; MotorLink l(P);
    const char* fill = "0123456789012345678901234567890123456789012345678"; // 49 bytes
    P.print(fill);
    long be = P.blockEvents;
    bool ok = l.sendCommand(c);
    check(!ok && l.skippedSends() == 1 && P.blockEvents == be, "send refused (not blocked) when the TX buffer is nearly full");
    adv(20000);
    check(l.sendCommand(c), "and works again once it has drained");
  }

  printf("\n== fuzz: bit flips and lost bytes on a 10 ms cycle, 40000 packets ==\n");
  {
    FakeSerial M, S; M.peer = &S; S.peer = &M; M.capture = S.capture = false;
    MotorLink mEnd(M, 100), sEnd(S, 100);
    sEnd.setRpmLimit(150.0f); mEnd.setCurrentLimit(100.0f);
    srand(12345);
    M.flipProb = 0.004; M.dropProb = 0.004; S.flipProb = 0.004; S.dropProb = 0.004;
    std::set<int> sentRpm, sentAmps;
    long okCmd = 0, okSt = 0, falseCmd = 0, falseSt = 0, sentN = 0;
    for (int k = 0; k < 40000; k++) {
      LinkCommand cc; cc.rpm[0] = (float)(k % 140); cc.rpm[1] = -(float)((k * 7) % 140); cc.budgetA[0] = 10.0f + (k % 5); cc.budgetA[1] = 20.0f; cc.flags = 0;
      LinkStatus ss; ss.amps[0] = (float)(k % 60) * 0.5f; ss.amps[1] = (float)(k % 17); ss.flags = (uint8_t)(k % 3);
      mEnd.sendCommand(cc); sEnd.sendStatus(ss); sentN++;
      adv(10000);
      uint8_t g = sEnd.poll();
      if (g & MotorLink::GOT_COMMAND) {
        okCmd++;
        const LinkCommand& r = sEnd.command();
        bool legit = (r.rpm[0] == floorf(r.rpm[0]) && r.rpm[0] >= 0 && r.rpm[0] < 140 && r.rpm[1] == floorf(r.rpm[1]) && r.rpm[1] <= 0 && r.rpm[1] > -140 &&
                      r.budgetA[1] == 20.0f && r.budgetA[0] >= 10.0f && r.budgetA[0] <= 14.0f && r.flags == 0);
        if (!legit) falseCmd++;
      }
      g = mEnd.poll();
      if (g & MotorLink::GOT_STATUS) {
        okSt++;
        const LinkStatus& r = mEnd.status();
        bool legit = (r.amps[1] == floorf(r.amps[1]) && r.amps[1] >= 0 && r.amps[1] < 17 && r.amps[0] >= 0 && r.amps[0] <= 30 && r.flags <= 2 &&
                      fabsf(r.amps[0] * 2 - roundf(r.amps[0] * 2)) < 1e-6f);
        if (!legit) falseSt++;
      }
    }
    printf("  (info) bytes: %ld sent, %ld lost, %ld flipped on the master port; commands accepted %ld of %ld, status %ld of %ld\n",
           M.bytesSent, M.bytesLost, M.bytesFlipped, okCmd, sentN, okSt, sentN);
    check(falseCmd == 0 && falseSt == 0, "corrupted packets accepted as good: commands %ld, status %ld", falseCmd, falseSt);
    // ~0.8 % of bytes hit -> about 17 % of 23-byte frames hit; a lost byte also swallows the start of the next frame.
    check(okCmd > 0.70 * sentN && okSt > 0.75 * sentN, "as many packets get through as the error rate allows (%.1f %%, %.1f %%)", 100.0 * okCmd / sentN, 100.0 * okSt / sentN);
  }

  printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
