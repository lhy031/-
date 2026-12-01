/* Standalone regression test for the cwsPollRx websocket frame parser.
 *
 * Extracts the parser state machine from DoorbellBridge/main/main.c and
 * feeds it the exact frame sequences the relay.js server produces:
 *   - small text frames  {"sv":1} / {"sa":1}   (7 bytes, l7 < 126)
 *   - 2049-byte binary PCM-down frames          (tag 0x03 + 2048 pcm, l7==126)
 *   - ping frames (empty)
 * Run: gcc -o ws_parser_test ws_parser_test.c && ./ws_parser_test
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>

/* ---- extracted parser state (mirror of main.c) ---------------------- */
static uint8_t s_rHdr[10];
static int s_rHdrN = 0;
static int s_rExt = 0;
static uint8_t s_rOp = 0;
static uint32_t s_rLeft = 0;
static uint8_t s_rPl[4096];
static uint32_t s_rPi = 0;

/* ---- frame capture --------------------------------------------------- */
static char    lastText[256];
static int     nText = 0, nBin = 0, nBinZero = 0, nPong = 0, nClose = 0;
static uint8_t lastBinTag = 0;
static uint32_t lastBinLen = 0;

static void cwsResetRx(void) {
  s_rHdrN = 0;
  s_rExt = 0;
  s_rLeft = 0;
  s_rPi = 0;
}

static void cloudHandleText(const uint8_t *d, size_t n) {
  nText++;
  if (n >= sizeof(lastText)) n = sizeof(lastText) - 1;
  memcpy(lastText, d, n);
  lastText[n] = 0;
}

static void cwsHandleFrame(uint8_t op, const uint8_t *payload, size_t n) {
  if (op == 0x1) {
    cloudHandleText(payload, n);
  } else if (op == 0x2) {
    nBin++;
    if (n == 0) { nBinZero++; return; }
    lastBinTag = payload[0];
    lastBinLen = n;
  } else if (op == 0x8) {
    nClose++;
  } else if (op == 0x9) {
    /* ping -> pong (tx not modeled) */
  } else if (op == 0xA) {
    nPong++;
  }
}

/* mirror of the FIXED cwsPollRx inner loop; feed one byte, returns nothing */
static void feed(uint8_t ch) {
  if (s_rLeft > 0) {
    if (s_rLeft <= sizeof(s_rPl))
      s_rPl[s_rPi++] = ch;
    if (--s_rLeft == 0) {
      uint8_t op = s_rOp;
      uint32_t n = s_rPi;

      cwsResetRx();
      cwsHandleFrame(op, s_rPl, n);
    }
    return;
  }

  /* header phase */
  if (s_rHdrN < (int)sizeof(s_rHdr))
    s_rHdr[s_rHdrN++] = ch;

  if (s_rHdrN == 2) {
    uint8_t l7 = s_rHdr[1] & 0x7F;
    s_rOp = s_rHdr[0] & 0x0F;
    if (l7 < 126) {
      s_rLeft = l7;
      if (s_rLeft == 0) {
        uint8_t op = s_rOp;
        cwsResetRx();
        cwsHandleFrame(op, NULL, 0);
      }
    } else {
      s_rExt = (l7 == 126) ? 2 : 8;
    }
  } else if (s_rExt > 0 && s_rHdrN == 2 + s_rExt) {
    uint32_t l = 0;
    int i;

    for (i = 0; i < s_rExt; i++)
      l = (l << 8) | s_rHdr[2 + i];
    s_rExt = 0;
    s_rLeft = l;
    if (l == 0) {
      uint8_t op = s_rOp;
      cwsResetRx();
      cwsHandleFrame(op, NULL, 0);
    }
  } else if (s_rHdrN >= (int)sizeof(s_rHdr)) {
    cwsResetRx(); /* defensive: never happen        */
  }
}

/* ---- server-side frame builders (relay.js / ws library behaviour) --- */
static void sendFrame(const uint8_t *payload, uint32_t len, uint8_t op) {
  uint8_t hdr[10];
  int hn = 0;

  hdr[hn++] = 0x80 | op;
  if (len < 126) {
    hdr[hn++] = (uint8_t)len;
  } else if (len <= 0xFFFF) {
    hdr[hn++] = 126;
    hdr[hn++] = (uint8_t)(len >> 8);
    hdr[hn++] = (uint8_t)len;
  } else {
    hdr[hn++] = 127;
    for (int i = 7; i >= 0; i--)
      hdr[hn++] = (uint8_t)(len >> (8 * i));
  }
  for (int i = 0; i < hn; i++) feed(hdr[i]);
  for (uint32_t i = 0; i < len; i++) feed(payload[i]);
}

static void sendText(const char *s) { sendFrame((const uint8_t *)s, strlen(s), 0x1); }

#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); fails++; } \
  } while (0)

int main(void) {
  int fails = 0;
  uint8_t pcm[2049];

  memset(pcm, 0x03, sizeof(pcm)); /* tag 0x03 + pcm payload */
  pcm[0] = 0x03;

  /* scenario: watcher joins, relay pushes sv/sa, browser talks (2049-byte
     pcm-down frames), relay re-sends sv on reconnect flapping */
  sendText("{\"sv\":1}");
  CHECK(nText == 1 && strcmp(lastText, "{\"sv\":1}") == 0);
  CHECK(nBinZero == 0);

  sendText("{\"sa\":1}");
  CHECK(nText == 2 && strcmp(lastText, "{\"sa\":1}") == 0);

  /* the killer frame: 2049 bytes -> l7==126 extended length */
  sendFrame(pcm, sizeof(pcm), 0x2);
  CHECK(nBin == 1 && nBinZero == 0);
  CHECK(lastBinTag == 0x03 && lastBinLen == 2049);

  /* after the big frame the stream must still be in sync */
  sendText("{\"sv\":0}");
  CHECK(nText == 3 && strcmp(lastText, "{\"sv\":0}") == 0);
  sendText("{\"sv\":1}");
  CHECK(nText == 4 && strcmp(lastText, "{\"sv\":1}") == 0);

  /* rapid interleave, exactly like talk audio during a call */
  for (int i = 0; i < 50; i++) {
    sendFrame(pcm, sizeof(pcm), 0x2);
    if (i % 10 == 0) sendText("{\"ev\":\"pir\"}");
  }
  CHECK(nBin == 51 && nBinZero == 0);
  CHECK(nText == 9 && strcmp(lastText, "{\"ev\":\"pir\"}") == 0);
  CHECK(lastBinTag == 0x03 && lastBinLen == 2049);

  /* ping (empty) must not disturb anything */
  sendFrame(NULL, 0, 0x9);
  sendText("{\"sa\":0}");
  CHECK(nText == 10 && strcmp(lastText, "{\"sa\":0}") == 0);

  /* zero-length text is legal too (ws keepalive-style) */
  sendFrame(NULL, 0, 0x1);
  CHECK(nText == 11 && lastText[0] == 0);

  if (fails == 0)
    printf("ALL PASS\n");
  else
    printf("%d FAILURES\n", fails);
  return fails ? 1 : 0;
}
