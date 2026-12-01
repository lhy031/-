/* ==========================================================================
 *  DoorbellBridge -- ESP32-S3 WiFi gateway for the STM32 doorbell
 * ==========================================================================
 *  The old AT-firmware ESP-01S is retired. This board now owns:
 *      - WiFi station
 *      - the HTTP server (control page, /mjpeg, /audio, /talk, /intercom)
 *      - the bemfa cloud link (doorbell notifications + "unlock/lock/snap")
 *  and talks to the STM32 over a framed binary UART link:
 *
 *      AA 55 | TYPE | LEN_LO | LEN_HI | PAYLOAD | CRC16
 *      CRC16-CCITT (0x1021, init 0xFFFF) over TYPE..PAYLOAD
 *
 *      STM32 -> ESP32 : VIDEO / AUDIO_UP / EVENT
 *      ESP32 -> STM32 : AUDIO_DOWN / CMD
 *
 *  Board: ESP32-S3-N16R8 (16 MB flash, 8 MB OPI PSRAM), native ESP-IDF 6.1
 *  Wiring to the STM32 (USART3):
 *      STM32 PB10 (TX) -> ESP32 GPIO10 (RX)
 *      STM32 PB11 (RX) <- ESP32 GPIO11 (TX)
 *      GND common, both boards powered separately
 *  The OV2640 remains on the STM32; this firmware relays its JPEG frames.
 * ========================================================================== */

#include "link_protocol.h"
#include "link_core.h"
#include "link_uart.h"
#include "audio_i2s.h"
#include "net_socket.h"
#include "tls_socket.h"
#include "wifi_native.h"
#include "system_native.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------- user configuration --------------------------- */
#define WIFI_SSID "Lhy"
#define WIFI_PASSWORD "12345678"
  
#define LINK_RX_PIN 10
#define LINK_TX_PIN 11

/* bemfa cloud (same account as before) */
#define BEMFA_UID "0ae8f825444a4152ae080a7b38074735"
#define BEMFA_TOPIC_NOTIFY "doorbell004" /* device -> phone  */
#define BEMFA_TOPIC_CTRL "doorbell006"   /* phone  -> device */

/* cloud relay (tencent cloud lightweight server, relay.js) */
#define CLOUD_HOST "6202cde7.r8.vip.cpolar.cn" /* active cpolar HTTPS tunnel   */
#define CLOUD_PORT 443
#define CLOUD_TOKEN "doorbell-token" /* must match relay.js TOKEN    */
#define CLOUD_TLS 1                  /* cpolar HTTPS tunnel on port 443 */

/* ------------------------- frame protocol ------------------------------- */
/* ------------------------- buffers -------------------------------------- */
#define VSLOTS 3
#define VSLOT_SIZE LINK_MAX_PAYLOAD /* must match STM32 payload limit */
#define ARING_SIZE 32768

typedef struct VSlot {
  uint8_t *buf;
  volatile size_t len;
  volatile uint32_t seq;
  volatile uint8_t busy; /* number of consumers writing it out */
} VSlot;

static VSlot s_vs[VSLOTS];
static volatile int s_vnew = -1;   /* newest published slot   */
static volatile int s_vwrite = -1; /* producer round robin    */
static volatile uint32_t s_vseq = 0;
static volatile uint32_t s_vdrop = 0;
static portMUX_TYPE s_vmux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_armux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t *s_aring = NULL;    /* audio up ring (pcm)     */
static volatile uint32_t s_arW = 0, s_arR = 0;

static volatile bool s_videoOn = false;    /* a browser watches /mjpeg */
static volatile bool s_audioOn = false;    /* a browser listens /audio */
static volatile bool s_cloudVideo = false; /* a cloud watcher views video */
static volatile bool s_cloudAudio = false; /* cloud wants upstream pcm    */
static volatile uint32_t s_arCloudR = 0;   /* cloud's own ring read cursor */
static volatile bool s_linkAlive = false;
static volatile bool s_pirFlag = false;

static int serverFd = -1;


/* ==========================================================================
 *  http connections
 *  NOTE: this block must stay above every function -- the arduino builder
 *  auto-inserts prototypes before the first function and Conn has to be a
 *  complete type by then.
 * ========================================================================== */
#define MAX_CONN 4
#define HDR_MAX 640

enum { CS_FREE = 0,
       CS_HDR,
       CS_TALK,
       CS_MJPEG,
       CS_AUDIO,
       CS_CLOSE };

typedef struct Conn {
  int fd;
  uint8_t state;
  char hdr[HDR_MAX];
  int hdrLen;
  uint32_t clen, got;
  uint32_t closeAt;
  uint32_t lastSeq;
} Conn;

static Conn s_conn[MAX_CONN];

static bool connConnected(const Conn *c) { return net_connected(c->fd) != 0; }
static int connRead(Conn *c, void *buf, size_t len) {
  return net_read(c->fd, buf, len);
}
static int connReadByte(Conn *c) { return net_read_byte(c->fd); }
static size_t connWrite(Conn *c, const void *buf, size_t len) {
  int n = net_write(c->fd, buf, len, 2000);
  return n > 0 ? (size_t)n : 0;
}
static void connClose(Conn *c) {
  net_close(c->fd);
  c->fd = -1;
}

/* ==========================================================================
 *  control page (same UI as the old STM32 server)
 * ========================================================================== */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#define s_page s_page_legacy
static const char s_page[] = "<!DOCTYPE html><html><head><meta charset=utf-8>\n<meta name=viewport content='width=device-width,initial-scale=1'>\n<title>Doorbell</title><style>\nbody{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}\nimg{width:100%;max-width:480px;background:#000;margin-top:8px}\nbutton{font-size:18px;padding:12px 22px;margin:8px;border-radius:8px;border:0;color:#fff}\n#ic{background:#26a}\n#tk{background:#2a7;touch-action:none;user-select:none;-webkit-user-select:none}\n.off{background:#555!important}\n#st{font-size:12px;color:#999;min-height:16px;padding:4px}\n</style></head><body>\n<img id=v>\n<div><button id=vv>Show Video</button><button id=ic>Start Intercom</button></div>\n<div><button id=tk class=off disabled>Mic OFF</button></div>\n<div id=st></div>\n<script>\nvar ac=null,pt=0,talking=false,micOn=false,micStream=null,icOn=false,akb='',micSt='',talkKB=0,talkFail=0;\nvar v=document.getElementById('v'),st=document.getElementById('st'),\nic=document.getElementById('ic'),tk=document.getElementById('tk'),\nvv=document.getElementById('vv');\nfunction rst(){st.textContent=akb+(micSt?(' | '+micSt):'');}\nvv.onclick=function(){akb='loading video...';rst();v.src='/mjpeg';};\nfunction play(u){var n=u.length>>1,b=ac.createBuffer(1,n,8000),d=b.getChannelData(0),i,s;\nfor(i=0;i<n;i++){s=u[2*i]|(u[2*i+1]<<8);if(s>32767)s-=65536;d[i]=s/32768;}\nvar o=ac.createBufferSource();o.buffer=b;o.connect(ac.destination);\nif(pt<ac.currentTime)pt=ac.currentTime+0.08;o.start(pt);pt+=b.duration;}\nfunction listen(){akb='req audio...';rst();\nvar sig=null,to=0;if(window.AbortController){var ctl=new AbortController();sig=ctl.signal;to=setTimeout(function(){ctl.abort();},5000);}\nfetch('/audio',sig?{signal:sig}:{}).then(function(r){if(to)clearTimeout(to);var rd=r.body.getReader(),acc=new Uint8Array(0),nb=0,nt=Date.now();\nfunction pump(){rd.read().then(function(x){if(x.done){if(icOn){akb='audio ended,retry';rst();setTimeout(listen,1000);}return;}\nvar t=new Uint8Array(acc.length+x.value.length);t.set(acc);t.set(x.value,acc.length);acc=t;nb+=x.value.length;\nvar nw=Date.now();if(nw-nt>1000){akb='audio '+(nb/1024).toFixed(1)+'KB';rst();nt=nw;}\nvar m=acc.length-acc.length%4096;\nif(m>=4096){play(acc.subarray(0,m));acc=acc.subarray(m);}pump();},function(){if(icOn){akb='audio lost,retry';rst();setTimeout(listen,1000);}});}pump();}\n,function(){if(icOn){akb='audio req fail,retry';rst();setTimeout(listen,1000);}});}\nfunction micLoop(s){var src=ac.createMediaStreamSource(s),p=ac.createScriptProcessor(2048,1,1),pcm=[],tq=[],tb=0;\nfunction tpump(){if(tb)return;var b=tq.shift();if(!b)return;tb=1;\nvar sg=null,to=0;if(window.AbortController){var ct=new AbortController();sg=ct.signal;to=setTimeout(function(){ct.abort();},4000);}\nfetch('/talk',sg?{method:'POST',body:b,signal:sg}:{method:'POST',body:b}).then(function(){if(to)clearTimeout(to);},function(){if(to)clearTimeout(to);talkFail++;})\n.then(function(){tb=0;talkKB+=2;micSt='talk '+talkKB+'KB';rst();tpump();});}\np.onaudioprocess=function(e){if(!talking)return;\nvar inp=e.inputBuffer.getChannelData(0),step=ac.sampleRate/8000,i,k;\nfor(i=0;i<inp.length;i+=step){var x=Math.max(-1,Math.min(1,inp[i|0]));pcm.push(x<0?x*32768:x*32767);}\nwhile(pcm.length>=1024){var b=new Uint8Array(2048);\nfor(k=0;k<1024;k++){var q=pcm[k]|0;b[2*k]=q&255;b[2*k+1]=(q>>8)&255;}\npcm=pcm.slice(1024);if(tq.length>8)tq.shift();tq.push(b);}tpump();};\nsrc.connect(p);p.connect(ac.destination);}\nfunction micReq(){if(micOn)return;if(!navigator.mediaDevices||!navigator.mediaDevices.getUserMedia){\nmicSt='Mic blocked: need secure-origin flag';rst();return;}\nmicSt='mic req...';rst();\ntry{navigator.mediaDevices.getUserMedia({audio:true}).then(function(s){micOn=true;micStream=s;micSt='mic on';rst();micLoop(s);})\n.catch(function(){micSt='MIC DENIED';rst();});}catch(x){micSt='mic err';rst();}}\nic.onclick=function(){\nif(!icOn){st.textContent='starting...';icOn=true;ic.textContent='Stop Intercom';\nif(!ac)ac=new(window.AudioContext||window.webkitAudioContext)();\nif(ac.state=='suspended')ac.resume();\nfetch('/intercom?start').then(function(){},function(){});listen();\ntalking=true;tk.disabled=false;tk.classList.remove('off');tk.textContent='Mic ON';micReq();}\nelse{icOn=false;talking=false;ic.textContent='Start Intercom';\ntk.disabled=true;tk.classList.add('off');tk.textContent='Mic OFF';\nif(micStream){var tr=micStream.getTracks(),ti;for(ti=0;ti<tr.length;ti++)tr[ti].stop();micStream=null;micOn=false;}\nfetch('/intercom?stop').then(function(){},function(){});\nakb='';micSt='';rst();v.src='/mjpeg';}};\ntk.onclick=function(){if(!icOn)return;talking=!talking;tk.textContent=talking?'Mic ON':'Mic OFF';if(!talking){tq.length=0;pcm.length=0;}};\nakb='loading video...';rst();v.src='/mjpeg';\n</script></body></html>";

/* ==========================================================================
 *  link transmit
 * ========================================================================== */
#undef s_page
#pragma GCC diagnostic pop
static const char s_page[] =
"<!DOCTYPE html><html><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>Doorbell</title><style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}"
"img{width:100%;max-width:480px;background:#000;margin-top:8px}"
"#st{font-size:12px;color:#999;min-height:16px;padding:4px}</style></head><body>"
"<img id=v><div id=st>starting video and intercom...</div><script>"
"var ac=null,pt=0,talking=true,micOn=false,icOn=false,akb='',micSt='',talkKB=0;"
"var v=document.getElementById('v'),st=document.getElementById('st');"
"function rst(){st.textContent=akb+(micSt?(' | '+micSt):'');}"
"function play(u){var n=u.length>>1,b=ac.createBuffer(1,n,8000),d=b.getChannelData(0),i,s;"
"for(i=0;i<n;i++){s=u[2*i]|(u[2*i+1]<<8);if(s>32767)s-=65536;d[i]=s/32768;}"
"var o=ac.createBufferSource();o.buffer=b;o.connect(ac.destination);"
"if(pt<ac.currentTime)pt=ac.currentTime+0.08;o.start(pt);pt+=b.duration;}"
"function listen(){akb='audio connecting...';rst();fetch('/audio').then(function(r){var rd=r.body.getReader(),acc=new Uint8Array(0),nt=Date.now(),nb=0;"
"function pump(){rd.read().then(function(x){if(x.done){if(icOn)setTimeout(listen,500);return;}"
"var t=new Uint8Array(acc.length+x.value.length);t.set(acc);t.set(x.value,acc.length);acc=t;nb+=x.value.length;"
"if(Date.now()-nt>1000){akb='audio '+(nb/1024).toFixed(1)+'KB';rst();nt=Date.now();}"
"var m=acc.length-acc.length%4096;if(m>=4096){play(acc.subarray(0,m));acc=acc.subarray(m);}pump();},function(){if(icOn)setTimeout(listen,500);});}pump();},function(){if(icOn)setTimeout(listen,500);});}"
"function micLoop(s){var src=ac.createMediaStreamSource(s),p=ac.createScriptProcessor(2048,1,1),pcm=[],tq=[],tb=0;"
"function tpump(){if(tb||!tq.length)return;var b=tq.shift();tb=1;fetch('/talk',{method:'POST',body:b}).then(function(){tb=0;talkKB+=2;micSt='talk '+talkKB+'KB';rst();tpump();},function(){tb=0;tpump();});}"
"p.onaudioprocess=function(e){var inp=e.inputBuffer.getChannelData(0),step=ac.sampleRate/8000,i,k;"
"for(i=0;i<inp.length;i+=step){var x=Math.max(-1,Math.min(1,inp[i|0]));pcm.push(x<0?x*32768:x*32767);}"
"while(pcm.length>=1024){var b=new Uint8Array(2048);for(k=0;k<1024;k++){var q=pcm[k]|0;b[2*k]=q&255;b[2*k+1]=(q>>8)&255;}pcm=pcm.slice(1024);if(tq.length>8)tq.shift();tq.push(b);}tpump();};"
"src.connect(p);var silent=ac.createGain();silent.gain.value=0;p.connect(silent);silent.connect(ac.destination);}"
"function micReq(){if(micOn||!navigator.mediaDevices||!navigator.mediaDevices.getUserMedia)return;"
"navigator.mediaDevices.getUserMedia({audio:true}).then(function(s){micOn=true;micSt='mic on';rst();micLoop(s);}).catch(function(){micSt='MIC DENIED';rst();});}"
"function startIntercom(){if(icOn)return;icOn=true;if(!ac)ac=new(window.AudioContext||window.webkitAudioContext)();"
"if(ac.state=='suspended')ac.resume();fetch('/intercom?start');listen();micReq();}"
"v.src='/mjpeg';startIntercom();rst();</script></body></html>";
static void sendCmd(uint8_t cmd, uint8_t arg) {
  int rc = link_uart_send_cmd(cmd, arg);
  /* PING goes out every 2 s: logging it would spam the console.
     every other command is user/cloud-triggered and worth a line. */
  if (cmd != LINK_C_PING)
    app_logf("link tx: cmd=0x%02X arg=0x%02X %s\n", cmd, arg,
             rc == 0 ? "ok" : "FAIL");
}

static void sendStreamState(void) {
  /* The camera stays active on the STM32; audio is handled by the ESP32.
     These flags only tell the STM32 which streams have active consumers. */
  uint8_t st = ((s_videoOn || s_cloudVideo) ? 0x01 : 0) | ((s_audioOn || s_cloudAudio) ? 0x02 : 0);

  sendCmd(LINK_C_STREAM_STATE, st);
}

/* ==========================================================================
 *  link receive
 * ========================================================================== */
static void slotRelease(int idx) {
  portENTER_CRITICAL(&s_vmux);
  if (s_vs[idx].busy)
    s_vs[idx].busy--;
  portEXIT_CRITICAL(&s_vmux);
}

static void publishVideo(const uint8_t *buf, size_t len) {
  int idx = -1;

  /* local lan page or a cloud relay watcher -- either counts as watching */
  if (!s_videoOn && !s_cloudVideo)
    return; /* nobody is watching: drop        */

  /* round robin, RESERVE a slot that no http task is sending from --
       the reservation is what makes the copy below safe against a consumer
       that picked the same slot a moment earlier */
  portENTER_CRITICAL(&s_vmux);
  for (int k = 1; k <= VSLOTS; k++) {
    int cand = (s_vwrite + k) % VSLOTS;
    if (s_vs[cand].busy == 0) {
      idx = cand;
      s_vs[cand].busy++;
      break;
    }
  }
  portEXIT_CRITICAL(&s_vmux);

  if (idx < 0) {
    s_vdrop++;
    return;
  }

  memcpy(s_vs[idx].buf, buf, len);

  portENTER_CRITICAL(&s_vmux);
  s_vs[idx].len = len;
  s_vs[idx].seq = ++s_vseq;
  s_vnew = idx;
  s_vwrite = idx;
  s_vs[idx].busy--;
  portEXIT_CRITICAL(&s_vmux);
}

static void audioPush(const uint8_t *buf, size_t len) {
  uint32_t w;

  if (!buf || !len || !s_aring)
    return;

  portENTER_CRITICAL(&s_armux);
  w = s_arW;

  for (size_t i = 0; i < len; i++) {
    uint32_t next = (w + 1) % ARING_SIZE;
    if (next == s_arR) /* full: drop the oldest byte */
      s_arR = (s_arR + 1) % ARING_SIZE;
    s_aring[w] = buf[i];
    w = next;
  }
  s_arW = w;
  portEXIT_CRITICAL(&s_armux);
}

static void audioMicCallback(const uint8_t *pcm, size_t len) {
  audioPush(pcm, len);
}

static void linkFrameCallback(uint8_t type, const uint8_t *payload,
                              uint16_t len, void *ctx) {
  (void)ctx;

  s_linkAlive = true;
  switch (type) {
    case LINK_T_VIDEO:
      publishVideo(payload, len);
      break;
    case LINK_T_AUDIO_UP:
      audioPush(payload, len);
      break;
    case LINK_T_EVENT:
      if (len < 1)
        break;
      switch (payload[0]) {
        case LINK_E_PIR:
          s_pirFlag = true;
          break;
        case LINK_E_BOOT:
          app_logln("stm32: boot event");
          break;
        default:
          break;
      }
      break;
    default:
      break;
  }
}
/* ==========================================================================
 *  http connection helpers
 * ========================================================================== */

/* derive the stream flags from the live connection table (not from
   connect/disconnect events: an old /mjpeg socket may linger while the page
   already opened a new one, and its close must not stop the new stream) */
static void updateStreamFlags(void) {
  bool v = false, a = false;

  for (int i = 0; i < MAX_CONN; i++) {
    if (s_conn[i].state == CS_MJPEG) v = true;
    if (s_conn[i].state == CS_AUDIO) a = true;
  }
  if (s_cloudVideo) v = true;
  if (s_cloudAudio) a = true;

  if (v != s_videoOn || a != s_audioOn) {
    s_videoOn = v;
    s_audioOn = a;
    sendStreamState();
  }
}

static void connReset(Conn *c) {
  connClose(c);
  c->state = CS_FREE;
  c->hdrLen = 0;
  c->clen = c->got = 0;
  c->lastSeq = 0;

  updateStreamFlags();
}

static void sendSmallResponse(Conn *c, const char *status, const char *body,
                              const char *ctype) {
  char hdr[192];
  int n;

  n = snprintf(hdr, sizeof(hdr),
               "HTTP/1.1 %s\r\n"
               "Content-Type: %s\r\n"
               "Content-Length: %u\r\n"
               "Connection: close\r\n"
               "\r\n",
               status, ctype, (unsigned)strlen(body));
  connWrite(c, (const uint8_t *)hdr, n);
  connWrite(c, (const uint8_t *)body, strlen(body));

  c->state = CS_CLOSE;
  c->closeAt = app_time_ms() + 300; /* let the tcp tx buffer drain */
}

static void sendOk(Conn *c) {
  sendSmallResponse(c, "200 OK", "ok", "text/plain");
}

static void sendPage(Conn *c) {
  char hdr[192];
  int n = snprintf(hdr, sizeof(hdr),
                   "HTTP/1.1 200 OK\r\n"
                   "Content-Type: text/html; charset=utf-8\r\n"
                   "Content-Length: %u\r\n"
                   "Connection: close\r\n"
                   "\r\n",
                   (unsigned)strlen(s_page));
  connWrite(c, (const uint8_t *)hdr, n);
  connWrite(c, (const uint8_t *)s_page, strlen(s_page));

  c->state = CS_CLOSE;
  c->closeAt = app_time_ms() + 300;
}

static void handleRequest(Conn *c) {
  char method[8] = { 0 };
  char path[96] = { 0 };
  uint32_t clen = 0;
  char *p;

  if (sscanf(c->hdr, "%7s %95s", method, path) != 2) {
    sendSmallResponse(c, "400 Bad Request", "bad", "text/plain");
    return;
  }

  p = strstr(c->hdr, "Content-Length:");
  if (p == NULL) p = strstr(c->hdr, "content-length:");
  if (p != NULL)
    clen = (uint32_t)strtoul(p + 15, NULL, 10);

  if (strcmp(method, "POST") == 0 && strcmp(path, "/talk") == 0) {
    c->state = CS_TALK;
    c->clen = clen;
    c->got = 0;
    return;
  }

  if (strcmp(method, "GET") != 0) {
    sendSmallResponse(c, "405 Method Not Allowed", "no", "text/plain");
    return;
  }

  if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
    sendPage(c);
    return;
  }

  if (strcmp(path, "/mjpeg") == 0) {
    const char *h =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
      "Cache-Control: no-cache\r\n"
      "Connection: close\r\n"
      "\r\n";
    connWrite(c, (const uint8_t *)h, strlen(h));
    c->state = CS_MJPEG;
    c->lastSeq = 0;
    updateStreamFlags();
    return;
  }

  if (strcmp(path, "/audio") == 0) {
    const char *h =
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: application/octet-stream\r\n"
      "Cache-Control: no-cache\r\n"
      "Connection: close\r\n"
      "\r\n";
    connWrite(c, (const uint8_t *)h, strlen(h));
    portENTER_CRITICAL(&s_armux);
    s_arR = s_arW; /* start from live audio only */
    portEXIT_CRITICAL(&s_armux);
    c->state = CS_AUDIO;
    updateStreamFlags();
    return;
  }

  if (strcmp(path, "/intercom?start") == 0) {
    sendCmd(LINK_C_INTERCOM_ON, 0);
    sendOk(c);
    return;
  }

  if (strcmp(path, "/intercom?stop") == 0) {
    sendCmd(LINK_C_INTERCOM_OFF, 0);
    sendOk(c);
    return;
  }

  if (strcmp(path, "/mictest?on") == 0) {
    sendCmd(LINK_C_MIC_LOOP_ON, 0);
    sendOk(c);
    return;
  }

  if (strcmp(path, "/mictest?off") == 0) {
    sendCmd(LINK_C_MIC_LOOP_OFF, 0);
    sendOk(c);
    return;
  }

  if (strcmp(path, "/snap") == 0) {
    sendCmd(LINK_C_SNAP, 0);
    sendOk(c);
    return;
  }

  if (strcmp(path, "/status") == 0) {
    char body[256];
    char ip[16] = "0.0.0.0";
    (void)app_wifi_get_ip(ip, sizeof(ip));

    snprintf(body, sizeof(body),
             "{\"ip\":\"%s\",\"rssi\":%d,\"link\":%s,\"video\":%s,"
             "\"audio\":%s,\"frames\":%lu,\"drop\":%lu,\"heap\":%lu}",
             ip, app_wifi_get_rssi(),
             s_linkAlive ? "up" : "down",
             s_videoOn ? "on" : "off",
             s_audioOn ? "on" : "off",
             (unsigned long)s_vseq, (unsigned long)s_vdrop,
             (unsigned long)app_free_heap());
    sendSmallResponse(c, "200 OK", body, "application/json");
    return;
  }

  sendSmallResponse(c, "404 Not Found", "nf", "text/plain");
}

static void readHeader(Conn *c) {
  while (c->hdrLen < (HDR_MAX - 1)) {
    int ch = connReadByte(c);

    if (ch < 0)
      break;
    c->hdr[c->hdrLen++] = (char)ch;

    if (c->hdrLen >= 4 && memcmp(c->hdr + c->hdrLen - 4, "\r\n\r\n", 4) == 0) {
      c->hdr[c->hdrLen] = 0;
      handleRequest(c);
      return;
    }
  }

  if (!connConnected(c))
    connReset(c);
}

static void readTalk(Conn *c) {
  uint8_t tmp[1024];

  while (c->got < c->clen) {
    size_t want = c->clen - c->got;
    if (want > sizeof(tmp)) want = sizeof(tmp);

    int n = connRead(c, tmp, want);
    if (n <= 0) {
      if (!connConnected(c))
        connReset(c);
      return;
    }

    audio_i2s_play_pcm8(tmp, (size_t)n);
    c->got += (uint32_t)n;
  }

  sendOk(c);
}

static void sendMjpegFrame(Conn *c) {
  int idx = -1;
  uint32_t seq = 0;
  char h[128];
  int n;

  portENTER_CRITICAL(&s_vmux);
  if (s_vnew >= 0 && s_vs[s_vnew].seq != c->lastSeq) {
    idx = s_vnew;
    s_vs[idx].busy++; /* reserve while we write it out */
    seq = s_vs[idx].seq;
  }
  portEXIT_CRITICAL(&s_vmux);

  if (idx < 0) {
    app_delay_ms(1);
    if (!connConnected(c))
      connReset(c);
    return;
  }

  VSlot *v = &s_vs[idx];
  size_t len = v->len;
  n = snprintf(h, sizeof(h),
               "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
               (unsigned)len);

  bool ok = (connWrite(c, (const uint8_t *)h, n) == n);
  if (ok && len)
    ok = (connWrite(c, v->buf, len) == len);
  if (ok)
    ok = (connWrite(c, (const uint8_t *)"\r\n", 2) == 2);

  slotRelease(idx);
  c->lastSeq = seq;

  if (!ok || !connConnected(c))
    connReset(c);
}

static void sendAudioChunk(Conn *c) {
  uint8_t tmp[1024];
  uint32_t r;
  uint32_t w;
  size_t n = 0;

  portENTER_CRITICAL(&s_armux);
  r = s_arR;
  w = s_arW;
  while (r != w && n < sizeof(tmp)) {
    tmp[n++] = s_aring[r];
    r = (r + 1) % ARING_SIZE;
  }
  s_arR = r;
  portEXIT_CRITICAL(&s_armux);

  if (n == 0) {
    app_delay_ms(2);
    if (!connConnected(c))
      connReset(c);
    return;
  }

  if (connWrite(c, tmp, n) != n || !connConnected(c))
    connReset(c);
}

static void pollConn(Conn *c) {
  if (c->state == CS_FREE)
    return;

  if (!connConnected(c) && c->state != CS_TALK && c->state != CS_CLOSE) {
    connReset(c);
    return;
  }

  switch (c->state) {
    case CS_HDR:
      readHeader(c);
      break;
    case CS_TALK:
      readTalk(c);
      break;
    case CS_MJPEG:
      sendMjpegFrame(c);
      break;
    case CS_AUDIO:
      sendAudioChunk(c);
      break;
    case CS_CLOSE:
      if ((int32_t)(app_time_ms() - c->closeAt) >= 0)
        connReset(c);
      break;
    default:
      connReset(c);
      break;
  }
}

static void addConn(int fd) {
  int i;

  for (i = 0; i < MAX_CONN; i++) {
    if (s_conn[i].state == CS_FREE) {
      s_conn[i].fd = fd;
      s_conn[i].state = CS_HDR;
      s_conn[i].hdrLen = 0;
      s_conn[i].clen = 0;
      s_conn[i].got = 0;
      s_conn[i].lastSeq = 0;
      return;
    }
  }

  net_close(fd); /* no free slot */
}

/* ==========================================================================
 *  bemfa cloud link (native tcp, port 8344)
 * ========================================================================== */
static int s_bf_fd = -1;
static uint32_t s_bfHbMs = 0;

static void bemfaWechatAlert(void) {
  int fd = net_connect("apis.bemfa.com", 80, 3000);
  char req[384];
  int n;

  if (fd < 0)
    return;

  n = snprintf(req, sizeof(req),
               "GET /vb/wechat/v1/wechatAlert?uid=%s&device=doorbell"
               "&message=doorbell%%20ring HTTP/1.1\r\n"
               "Host: apis.bemfa.com\r\n"
               "Connection: close\r\n\r\n", BEMFA_UID);
  (void)net_write(fd, req, (size_t)n, 1500);

  uint32_t t = app_time_ms();
  while (app_time_ms() - t < 1500) {
    uint8_t buf[64];
    int avail = net_available(fd);
    if (avail > (int)sizeof(buf)) avail = sizeof(buf);
    if (avail > 0) (void)net_read(fd, buf, (size_t)avail);
    app_delay_ms(10);
  }
  net_close(fd);
}

static void bemfaHandleLine(char *line) {
  /* phone -> device command lines look like:
       cmd=2&uid=...&topic=doorbell006&msg=unlock */
  char *m = strstr(line, "msg=");

  if (m == NULL)
    return;

  m += 4;
  app_logf("bemfa cmd: %s\n", m);

  if (strstr(m, "unlock"))
    sendCmd(LINK_C_LED_ON, 0);
  else if (strstr(m, "lock"))
    sendCmd(LINK_C_LED_OFF, 0);
  else if (strstr(m, "snap"))
    sendCmd(LINK_C_SNAP, 0);
}

static void bemfaTask(void *pv) {
  char line[256];
  int ll = 0;
  uint32_t lastTry = 0;

  (void)pv;

  for (;;) {
    /* ---- PIR -> phone notifications ------------------------------ */
    if (s_pirFlag) {
      s_pirFlag = false;
      if (s_bf_fd >= 0 && net_connected(s_bf_fd)) {
        char msg[256];
        int n = snprintf(msg, sizeof(msg),
                         "cmd=2&uid=%s&topic=%s&msg=doorbell%%20ring\r\n",
                         BEMFA_UID, BEMFA_TOPIC_NOTIFY);
        (void)net_write(s_bf_fd, msg, (size_t)n, 1500);
        app_logln("bemfa: pir notify sent");
      }
      bemfaWechatAlert();
    }

    /* ---- (re)connect --------------------------------------------- */
    if (s_bf_fd < 0 || !net_connected(s_bf_fd)) {
      if (s_bf_fd >= 0) {
        net_close(s_bf_fd);
        s_bf_fd = -1;
      }
      if (app_time_ms() - lastTry > 5000) {
        lastTry = app_time_ms();
        app_logln("bemfa: connecting...");
        s_bf_fd = net_connect("bemfa.com", 8344, 5000);
        if (s_bf_fd >= 0) {
          char msg[256];
          int n = snprintf(msg, sizeof(msg),
                           "cmd=1&uid=%s&topic=%s\r\n",
                           BEMFA_UID, BEMFA_TOPIC_CTRL);
          (void)net_write(s_bf_fd, msg, (size_t)n, 1500);
          s_bfHbMs = app_time_ms();
          app_logln("bemfa: subscribed");
        }
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    /* ---- receive ------------------------------------------------ */
    while (net_available(s_bf_fd) > 0) {
      int ch = net_read_byte(s_bf_fd);
      if (ch < 0)
        break;
      if (ch == '\n') {
        line[ll] = 0;
        if (ll && line[ll - 1] == '\r')
          line[ll - 1] = 0;
        bemfaHandleLine(line);
        ll = 0;
      } else if (ll < (int)sizeof(line) - 1) {
        line[ll++] = (char)ch;
      }
    }

    /* ---- heartbeat: at least once every 60 s -------------------- */
    if (app_time_ms() - s_bfHbMs > 30000) {
      s_bfHbMs = app_time_ms();
      static const char ping[] = "cmd=0&msg=ping\r\n";
      (void)net_write(s_bf_fd, ping, sizeof(ping) - 1, 1500);
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

/* ==========================================================================
 *  cloud relay (minimal websocket client, no external library)
 *  the ESP32 pushes video/audio to the relay over one TLS socket and takes
 *  talk audio + commands back. binary tag byte prepends every frame:
 *      dev  -> relay : 0x01 jpeg | 0x02 pcm up | 0x04 ADPCM up
 *      relay-> dev   : 0x03 pcm down | 0x05 ADPCM down
 *                                                {"cmd":"..."}
 *  client->server frames MUST be masked; server->client frames are not.
 * ========================================================================== */
static tls_client_t s_cws;

static bool s_cwsUp = false;
static uint32_t s_cwsLastTry = 0;
static uint32_t s_cloudLastSeq = 0; /* video slot seq already pushed      */
static uint32_t s_cloudVB = 0, s_cloudAB = 0, s_cloudTF = 0;
static volatile uint32_t s_videoMaxSendMs = 0;
static uint32_t s_downPackets, s_downLastMs, s_downMaxGapMs;

/* rx parser state (file scope so a reconnect can reset it) */
/* header is 2 bytes + up to 8 extended-length bytes = 10              */
static uint8_t s_rHdr[10];
static int s_rHdrN = 0;
static int s_rExt = 0;
static uint8_t s_rOp = 0;
static uint32_t s_rLeft = 0;
/* A phone PCM websocket message is 2049 bytes: tag byte + 2048 PCM bytes.
   Leave headroom so the parser never drops the tag on an exactly-full frame. */
static uint8_t s_rPl[4096];
static uint32_t s_rPi = 0;

/* tx masking state: one frame = cwsBegin(len) + any number of cwsWrite() */
static uint8_t s_mk[4];
static uint32_t s_mkOff = 0;

/* IMA ADPCM cuts each 32 ms voice block from 512 bytes to 131 bytes.  Each
   packet carries its own predictor/index, so dropping a stale real-time
   packet cannot corrupt later audio.  Tags 0x02/0x03 remain accepted for
   compatibility with older pages. */
static const int8_t s_imaIndex[16] = {
  -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8
};
static const int16_t s_imaStep[89] = {
  7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,
  34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,
  157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,
  724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,
  3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,
  15289,16818,18500,20350,22385,24623,27086,29794,32767
};

static uint8_t imaEncodeNibble(int sample, int *pred, int *index) {
  int step = s_imaStep[*index];
  int diff = sample - *pred;
  int code = 0;
  int delta = step >> 3;

  if (diff < 0) { code = 8; diff = -diff; }
  if (diff >= step) { code |= 4; diff -= step; delta += step; }
  step >>= 1;
  if (diff >= step) { code |= 2; diff -= step; delta += step; }
  step >>= 1;
  if (diff >= step) { code |= 1; delta += step; }

  if (code & 8) *pred -= delta; else *pred += delta;
  if (*pred > 32767) *pred = 32767;
  if (*pred < -32768) *pred = -32768;
  *index += s_imaIndex[code];
  if (*index < 0) *index = 0;
  if (*index > 88) *index = 88;
  return (uint8_t)code;
}

/* pcmLen must be 512 bytes (256 mono s16le samples); returns 131 bytes. */
static size_t imaEncodeBlock(const uint8_t *pcm, size_t pcmLen,
                             uint8_t *out, size_t outCap) {
  size_t samples = pcmLen / 2;
  size_t i;
  int pred, index = 20;

  if (samples == 0 || (samples & 1) || outCap < 3 + samples / 2)
    return 0;
  pred = (int16_t)((uint16_t)pcm[0] | ((uint16_t)pcm[1] << 8));
  out[0] = (uint8_t)pred;
  out[1] = (uint8_t)((uint16_t)pred >> 8);
  out[2] = (uint8_t)index;
  for (i = 0; i < samples; i += 2) {
    int s0 = (int16_t)((uint16_t)pcm[2*i] | ((uint16_t)pcm[2*i+1] << 8));
    int s1 = (int16_t)((uint16_t)pcm[2*i+2] | ((uint16_t)pcm[2*i+3] << 8));
    uint8_t a = imaEncodeNibble(s0, &pred, &index);
    uint8_t b = imaEncodeNibble(s1, &pred, &index);
    out[3 + i/2] = (uint8_t)(a | (b << 4));
  }
  return 3 + samples / 2;
}

static int16_t imaDecodeNibble(uint8_t code, int *pred, int *index) {
  int step = s_imaStep[*index];
  int delta = step >> 3;
  if (code & 1) delta += step >> 2;
  if (code & 2) delta += step >> 1;
  if (code & 4) delta += step;
  if (code & 8) *pred -= delta; else *pred += delta;
  if (*pred > 32767) *pred = 32767;
  if (*pred < -32768) *pred = -32768;
  *index += s_imaIndex[code & 15];
  if (*index < 0) *index = 0;
  if (*index > 88) *index = 88;
  return (int16_t)*pred;
}

static size_t imaDecodeBlock(const uint8_t *in, size_t inLen,
                             uint8_t *pcm, size_t pcmCap) {
  size_t i, o = 0;
  int pred, index;
  if (inLen < 4 || pcmCap < (inLen - 3) * 4)
    return 0;
  pred = (int16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
  index = in[2];
  if (index > 88) return 0;
  for (i = 3; i < inLen; i++) {
    uint8_t packed = in[i];
    int16_t s = imaDecodeNibble(packed & 15, &pred, &index);
    pcm[o++] = (uint8_t)s; pcm[o++] = (uint8_t)((uint16_t)s >> 8);
    s = imaDecodeNibble(packed >> 4, &pred, &index);
    pcm[o++] = (uint8_t)s; pcm[o++] = (uint8_t)((uint16_t)s >> 8);
  }
  return o;
}

static const char s_b64[] =
  "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static void b64enc(const uint8_t *in, size_t n, char *out) {
  size_t i;
  int o = 0;

  for (i = 0; i < n; i += 3) {
    uint32_t v = (uint32_t)in[i] << 16;
    if (i + 1 < n) v |= (uint32_t)in[i + 1] << 8;
    if (i + 2 < n) v |= in[i + 2];
    out[o++] = s_b64[(v >> 18) & 63];
    out[o++] = s_b64[(v >> 12) & 63];
    out[o++] = (i + 1 < n) ? s_b64[(v >> 6) & 63] : '=';
    out[o++] = (i + 2 < n) ? s_b64[v & 63] : '=';
  }
  out[o] = 0;
}

static bool cwsBegin(uint8_t opcode, size_t len) {
  uint8_t h[8];
  size_t hn;

  if (!tls_client_connected(&s_cws))
    return false;

  h[0] = 0x80 | opcode;
  if (len < 126) {
    h[1] = 0x80 | (uint8_t)len;
    hn = 2;
  } else if (len <= 0xFFFF) {
    h[1] = 0x80 | 126;
    h[2] = (uint8_t)(len >> 8);
    h[3] = (uint8_t)len;
    hn = 4;
  } else
    return false; /* our biggest frame is one jpeg slot */

  *(uint32_t *)s_mk = app_random_u32();
  h[hn++] = s_mk[0];
  h[hn++] = s_mk[1];
  h[hn++] = s_mk[2];
  h[hn++] = s_mk[3];
  s_mkOff = 0;

  if (tls_client_write(&s_cws, h, hn) != (int)hn) {
    /* a partial header write leaves a truncated frame on the wire and
       desyncs the server's parser -- treat the connection as dead so we
       reconnect with a clean stream instead of spraying corrupt frames */
    s_cwsUp = false;
    return false;
  }
  return true;
}

static bool cwsWrite(const uint8_t *p, size_t n) {
  uint8_t tmp[2048];
  size_t off = 0;

  while (off < n) {
    size_t c = n - off;
    size_t k;

    if (c > sizeof(tmp)) c = sizeof(tmp);
    for (k = 0; k < c; k++)
      tmp[k] = p[off + k] ^ s_mk[(s_mkOff + k) & 3];
    if (tls_client_write(&s_cws, tmp, c) != (int)c) {
      s_cwsUp = false; /* partial frame write: same desync story as above */
      return false;
    }
    s_mkOff += c;
    off += c;
  }
  return true;
}

/* one binary frame: tag byte + payload */
static bool cwsSendTagged(uint8_t tag, const uint8_t *payload, size_t len) {
  /* Send a small audio websocket message in one TLS write, rather than
     three separate TLS records for header, tag and samples. */
  if (tag == 0x04 && len <= 256) {
    uint8_t frame[8 + 1 + 256], key[4];
    uint32_t seed = app_random_u32();
    size_t hn, i, total = len + 1;
    if (!s_cwsUp || !tls_client_connected(&s_cws)) return false;
    frame[0] = 0x82;
    if (total < 126) { frame[1] = 0x80 | (uint8_t)total; hn = 2; }
    else { frame[1] = 0xFE; frame[2] = (uint8_t)(total >> 8);
           frame[3] = (uint8_t)total; hn = 4; }
    memcpy(key, &seed, sizeof(key));
    memcpy(frame + hn, key, sizeof(key)); hn += sizeof(key);
    frame[hn++] = tag ^ key[0];
    for (i = 0; i < len; ++i) frame[hn + i] = payload[i] ^ key[(i + 1) & 3];
    if (tls_client_write(&s_cws, frame, hn + len) != (int)(hn + len)) {
      s_cwsUp = false;
      return false;
    }
    return true;
  }
  if (!s_cwsUp)
    return false;
  if (!cwsBegin(0x2, len + 1))
    return false;
  if (!cwsWrite(&tag, 1))
    return false;
  return cwsWrite(payload, len);
}

static bool cwsSendText(const char *s) {
  if (!s_cwsUp)
    return false;
  if (!cwsBegin(0x1, strlen(s)))
    return false;
  return cwsWrite((const uint8_t *)s, strlen(s));
}

static bool cwsHandshake(tls_client_t *client, const char *path) {
  uint8_t key[16];
  char keyB64[25];
  char req[512];
  char line[256];
  int i;

  for (i = 0; i < 16; i++)
    key[i] = (uint8_t)app_random_u32();
  b64enc(key, 16, keyB64);

  int req_len = snprintf(req, sizeof(req),
                         "GET %s?token=%s HTTP/1.1\r\n"
                         "Host: %s:%u\r\n"
                         "Upgrade: websocket\r\n"
                         "Connection: Upgrade\r\n"
                         "Sec-WebSocket-Key: %s\r\n"
                         "Sec-WebSocket-Version: 13\r\n\r\n",
                         path, CLOUD_TOKEN, CLOUD_HOST, (unsigned)CLOUD_PORT, keyB64);
  if (tls_client_write(client, req, (size_t)req_len) != req_len)
    return false;

  if (tls_client_read_line(client, line, sizeof(line)) <= 0 ||
      strstr(line, " 101") == NULL) {
    app_logf("cloud: handshake rejected: %s", line);
    return false;
  }
  for (;;) {
    int n = tls_client_read_line(client, line, sizeof(line));
    if (n <= 0)
      return false;
    /* HTTP terminates its headers with CRLF CRLF.  read_line() retains
       both bytes, so the empty header line has length 2 ("\r\n"), not 1.
       With the old n <= 1 test the loop consumed the first websocket
       frames as if they were HTTP headers.  Continuous phone audio then
       kept this loop alive forever and the cloud TX loop never ran. */
    if ((n == 2 && line[0] == '\r' && line[1] == '\n') ||
        (n == 1 && line[0] == '\n'))
      break;
  }
  return true;
}

static void cwsResetRx(void) {
  s_rHdrN = 0;
  s_rExt = 0;
  s_rLeft = 0;
  s_rPi = 0;
}

static void cloudHandleText(const uint8_t *d, size_t n);

static void cwsHandleFrame(uint8_t op, const uint8_t *payload, size_t n) {
  if (op == 0x2 && n > 1 && (payload[0] == 0x03 || payload[0] == 0x05)) {
    uint32_t now = app_time_ms();
    if (s_downLastMs && now - s_downLastMs > s_downMaxGapMs)
      s_downMaxGapMs = now - s_downLastMs;
    s_downLastMs = now;
    s_downPackets++;
  }
  if (op == 0x1) {
    cloudHandleText(payload, n);
  } else if (op == 0x2 && n >= 1 && payload[0] == 0x03) {
    audio_i2s_play_pcm8(payload + 1, n - 1);
  } else if (op == 0x2 && n >= 5 && payload[0] == 0x05) {
    uint8_t pcm[1024];
    size_t pcmLen = imaDecodeBlock(payload + 1, n - 1, pcm, sizeof(pcm));
    if (pcmLen)
      audio_i2s_play_pcm8(pcm, pcmLen);
  } else if (op == 0x8) {
    s_cwsUp = false;
  } else if (op == 0x9) {
    /* Relay pings keep the long-lived tunnel alive. */
    if (cwsBegin(0xA, n) && n)
      (void)cwsWrite(payload, n);
  }
}

static void cloudHandleText(const uint8_t *d, size_t n) {
  char buf[96];

  if (n >= sizeof(buf))
    n = sizeof(buf) - 1;
  memcpy(buf, d, n);
  buf[n] = 0;
  app_logf("cloud cmd: %s\n", buf);

  if (strstr(buf, "\"sa\":1")) {
    if (!s_cloudAudio) {
      s_cloudAudio = true;
      sendStreamState();
    }
  } else if (strstr(buf, "\"sa\":0")) {
    if (s_cloudAudio) {
      s_cloudAudio = false;
      portENTER_CRITICAL(&s_armux);
      s_arCloudR = s_arW;
      portEXIT_CRITICAL(&s_armux);
      sendStreamState();
    }
  } else if (strstr(buf, "\"sv\":1")) {
    if (!s_cloudVideo) {
      s_cloudVideo = true;
      sendStreamState();
    }
  } else if (strstr(buf, "\"sv\":0")) {
    if (s_cloudVideo) {
      s_cloudVideo = false;
      sendStreamState();
    }
  } else if (strstr(buf, "unlock")) sendCmd(LINK_C_LED_ON, 0);
  else if (strstr(buf, "lock")) sendCmd(LINK_C_LED_OFF, 0);
  else if (strstr(buf, "snap")) sendCmd(LINK_C_SNAP, 0);
  else if (strstr(buf, "\"on\":1")) sendCmd(LINK_C_INTERCOM_ON, 0);
  else if (strstr(buf, "\"on\":0")) {
    sendCmd(LINK_C_INTERCOM_OFF, 0);
    /* keep the video request asserted after intercom exits */
    sendStreamState();
  }
}

static void cwsFeedByte(uint8_t ch) {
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
      /* extended length: wait for 2 (126) or 8 (127) length bytes */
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
    cwsResetRx();
  }
}

static void cwsPollRx(void) {
  static uint8_t rxbuf[2048];
  int n = tls_client_read(&s_cws, rxbuf, sizeof(rxbuf));
  int i;

  /* One TLS call can decrypt a whole group of websocket bytes.  The old
     byte-at-a-time path made thousands of esp_tls calls per second when the
     phone sent low-latency PCM, starving JPEG TX.  Parser state is retained
     across calls, so processing one bounded block preserves TX fairness. */
  if (n > 0) {
    for (i = 0; i < n; i++)
      cwsFeedByte(rxbuf[i]);
  } else if (n == TLS_IO_FATAL) {
    app_logln("cloud: fatal TLS read, reconnecting");
    s_cwsUp = false;
  }
}

/* Separate TLS connection and task: a blocked JPEG write cannot stop the
   audio/control task. Both connections still share the physical network. */
static void cloudVideoTask(void *pv) {
  tls_client_t video;
  uint32_t lastTry = 0, lastVideoMs = 0;
  bool connected = false;
  (void)pv;
  tls_client_init(&video);
  for (;;) {
    if (!s_cwsUp || !s_cloudVideo || !app_wifi_connected()) {
      if (connected) { tls_client_stop(&video); connected = false; }
      lastTry = 0;
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (!connected || !tls_client_connected(&video)) {
      connected = false;
      tls_client_stop(&video);
      if (lastTry && app_time_ms() - lastTry < 10000) {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
      lastTry = app_time_ms();
      app_logln("cloud video: connecting");
      if (!tls_client_connect(&video, CLOUD_HOST, CLOUD_PORT, 10000, 0) ||
          !cwsHandshake(&video, "/devvideo")) {
        app_logln("cloud video: connection failed");
        tls_client_stop(&video);
        continue;
      }
      tls_client_set_nonblock(&video);
      tls_client_set_timeout(&video, 2000);
      s_cloudLastSeq = 0;
      connected = true;
      app_logln("cloud video: connected");
    }

    int idx = -1;
    uint32_t seq = 0;
    portENTER_CRITICAL(&s_vmux);
    /* Space frame starts by at least 67 ms (~15 fps). Measure from the
       previous start, not the end of a potentially slow TLS write. */
    if (s_vnew >= 0 && s_vs[s_vnew].seq != s_cloudLastSeq &&
        app_time_ms() - lastVideoMs >= 67) {
      idx = s_vnew;
      s_vs[idx].busy++;
      seq = s_vs[idx].seq;
    }
    portEXIT_CRITICAL(&s_vmux);
    if (idx >= 0) {
      uint8_t h[8], key[4], tag = 1, buf[1024];
      size_t len = s_vs[idx].len, off = 0, k;
      uint32_t seed = app_random_u32(), start = app_time_ms();
      bool ok;
      lastVideoMs = start;
      memcpy(key, &seed, sizeof(key));
      h[0] = 0x82; h[1] = 0xFE;
      h[2] = (uint8_t)((len + 1) >> 8); h[3] = (uint8_t)(len + 1);
      memcpy(h + 4, key, 4);
      ok = tls_client_write(&video, h, sizeof(h)) == sizeof(h);
      tag ^= key[0];
      if (ok) ok = tls_client_write(&video, &tag, 1) == 1;
      while (ok && off < len) {
        size_t n = len - off;
        if (n > sizeof(buf)) n = sizeof(buf);
        for (k = 0; k < n; k++)
          buf[k] = s_vs[idx].buf[off + k] ^ key[(off + k + 1) & 3];
        ok = tls_client_write(&video, buf, n) == (int)n;
        off += n;
      }
      s_cloudLastSeq = seq;
      uint32_t videoEnd = app_time_ms();
      if (videoEnd - start > s_videoMaxSendMs)
        s_videoMaxSendMs = videoEnd - start;
      if (ok) s_cloudVB += len;
      else { s_cloudTF++; connected = false; tls_client_stop(&video); }
      slotRelease(idx);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

static void cloudTask(void *pv) {
  uint32_t dbgMs = 0;
  uint32_t audioDropped = 0, audioPackets = 0, maxBacklog = 0;
  uint32_t maxAudioGapMs = 0, lastAudioMs = 0;

  (void)pv;

  for (;;) {
    bool up = s_cwsUp && tls_client_connected(&s_cws);

    if (!up) {
      if (s_cwsUp) /* dropped mid-session            */
      {
        s_cwsUp = false;
        app_logln("cloud: disconnected");
      }
      s_cloudVideo = false;
      s_cloudAudio = false;
      cwsResetRx();
      /* Connect immediately after Wi-Fi comes up.  The old zero timestamp
         path waited a full ten seconds on every boot, so the public page
         showed a stale/blank image even though both boards were ready. Only
         failed or dropped sessions use the ten-second retry backoff. */
      if (app_wifi_connected() &&
          (s_cwsLastTry == 0 || app_time_ms() - s_cwsLastTry >= 10000)) {
        s_cwsLastTry = app_time_ms();
        app_logf("cloud: connecting %s:%u ...\n",
                      CLOUD_HOST, (unsigned)CLOUD_PORT);
        tls_client_init(&s_cws);
        if (tls_client_connect(&s_cws, CLOUD_HOST, CLOUD_PORT, 10000, 0)) {
          if (cwsHandshake(&s_cws, "/dev")) {
            s_cwsUp = true;
            tls_client_set_nonblock(&s_cws);
            s_cloudLastSeq = 0;
            s_arCloudR = s_arW;
            sendStreamState();
            cwsSendText("{\"ev\":\"hello\"}");
            app_logln("cloud: connected");
          } else
            tls_client_stop(&s_cws);
        } else
          app_logln("cloud: tcp connect failed");
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    cwsPollRx();

    /* Drain audio before video.  A congested TLS write for a JPEG must not
       leave the microphone ring waiting behind a whole video frame. */
    bool sentAudio = false;
    if (s_cloudAudio) {
      uint8_t tmp[512];
      uint8_t adpcm[131];
      uint32_t r, w;
      uint32_t n = 0;
      uint32_t avail;

      portENTER_CRITICAL(&s_armux);
      r = s_arCloudR;
      w = s_arW;
      avail = (w >= r) ? (w - r) : (ARING_SIZE - r + w);
      if (avail > maxBacklog) maxBacklog = avail;
      /* Real-time audio is not a file transfer.  Keep at most four 32 ms
         blocks, then drain one block per loop before another JPEG is begun.
         This preserves continuous speech across a slow JPEG write while
         still bounding capture-to-network delay to about 128 ms. */
      if (avail > sizeof(tmp) * 4u) {
        audioDropped += avail - sizeof(tmp) * 4u;
        r = (w + ARING_SIZE - sizeof(tmp) * 4u) % ARING_SIZE;
        avail = sizeof(tmp) * 4u;
      }
      if (avail >= sizeof(tmp)) {
        while (r != w && n < sizeof(tmp)) {
          tmp[n++] = s_aring[r];
          r = (r + 1) % ARING_SIZE;
        }
        s_arCloudR = r;
      }
      portEXIT_CRITICAL(&s_armux);
      if (n == sizeof(tmp)) {
        size_t an = imaEncodeBlock(tmp, n, adpcm, sizeof(adpcm));
        if (an && cwsSendTagged(0x04, adpcm, an)) {
          uint32_t nowAudio = app_time_ms();
          if (lastAudioMs && nowAudio - lastAudioMs > maxAudioGapMs)
            maxAudioGapMs = nowAudio - lastAudioMs;
          lastAudioMs = nowAudio;
          audioPackets++;
          s_cloudAB += an;
          sentAudio = true;
        }
      }
    } else {
      lastAudioMs = 0;
      portENTER_CRITICAL(&s_armux);
      s_arCloudR = s_arW; /* keep the cursor at the live edge */
      portEXIT_CRITICAL(&s_armux);
    }

    (void)sentAudio;

    if (app_time_ms() - dbgMs >= 10000) {
      dbgMs = app_time_ms();
      app_logf("cloud: %s cv=%d ca=%d videoKB=%lu audioKB=%lu txFail=%lu\n",
                    s_cwsUp ? "up" : "down",
                    s_cloudVideo ? 1 : 0, s_cloudAudio ? 1 : 0,
                    (unsigned long)(s_cloudVB / 1024),
                    (unsigned long)(s_cloudAB / 1024),
                    (unsigned long)s_cloudTF);
      app_logf("audio net diag 10s: packets=%lu dropped_bytes=%lu max_backlog_bytes=%lu max_audio_gap_ms=%lu max_jpeg_send_ms=%lu\n",
               (unsigned long)audioPackets, (unsigned long)audioDropped,
               (unsigned long)maxBacklog, (unsigned long)maxAudioGapMs,
               (unsigned long)s_videoMaxSendMs);
      app_logf("speaker net diag 10s: packets=%lu max_arrival_gap_ms=%lu\n",
               (unsigned long)s_downPackets, (unsigned long)s_downMaxGapMs);
      s_downPackets = s_downMaxGapMs = 0;
      if (s_downLastMs && app_time_ms() - s_downLastMs > 2000) s_downLastMs = 0;
      audioDropped = audioPackets = maxBacklog = maxAudioGapMs = 0;
      s_videoMaxSendMs = 0;
    }

    vTaskDelay(pdMS_TO_TICKS(3));
  }
}

/* ==========================================================================
 *  application init / loop
 * ========================================================================== */
static void *psAlloc(size_t n) {
  return app_psram_alloc(n);
}

static void linkHeartbeatTask(void *arg) {
  (void)arg;
  for (;;) {
    sendCmd(LINK_C_PING,
            (uint8_t)(((s_videoOn || s_cloudVideo) ? 0x01 : 0) |
                      ((s_audioOn || s_cloudAudio) ? 0x02 : 0)));
    if (s_linkAlive && !link_uart_online()) {
      s_linkAlive = false;
      app_logln("stm32 link lost");
    }
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

static void app_init(void) {
  app_log_init();
  app_delay_ms(300);
  app_logln("\nDoorbellBridge boot");

  s_aring = (uint8_t *)psAlloc(ARING_SIZE);
  for (int i = 0; i < VSLOTS; i++) {
    s_vs[i].buf = (uint8_t *)psAlloc(VSLOT_SIZE);
    s_vs[i].len = 0;
    s_vs[i].seq = 0;
    s_vs[i].busy = false;
  }
  if (s_aring == NULL || s_vs[0].buf == NULL) {
    app_logln("buffer alloc failed, halt");
    while (1) app_delay_ms(1000);
  }

  link_uart_init(LINK_BAUD, LINK_RX_PIN, LINK_TX_PIN,
                 linkFrameCallback, NULL);
  link_uart_start_task();
  xTaskCreatePinnedToCore(linkHeartbeatTask, "link_heartbeat", 3072,
                          NULL, 5, NULL, 1);

  app_logln("audio: initializing I2S...");
  {
    int audio_rc = audio_i2s_init(audioMicCallback);
    app_logf("audio: I2S init %s (%d)\n",
             audio_rc == 0 ? "OK" : "FAILED", audio_rc);
  }

  app_wifi_start(WIFI_SSID, WIFI_PASSWORD);
  app_log("wifi connecting");
  for (int i = 0; i < 60 && !app_wifi_connected(); i++) {
    app_delay_ms(500);
    app_log(".");
  }
  app_logln("");
  if (app_wifi_connected()) {
    char ip[16] = "0.0.0.0";
    (void)app_wifi_get_ip(ip, sizeof(ip));
    app_logf("wifi ok, http://%s:8080/\n", ip);
  }
  else
    app_logln("wifi FAILED, will keep retrying in loop");

  serverFd = net_server_start(8080, MAX_CONN);
  if (serverFd < 0)
    app_logln("http server start failed");

  /* the first bytes through the cloudflare tunnel can take 10+ s
       (cn -> lax edge -> tunnel -> pc), so the handshake read timeout
       must be generous or every attempt dies as "handshake rejected:".
       NOTE: Stream::setTimeout takes MILLISECONDS.                */
  tls_client_set_timeout(&s_cws, 15000);

  xTaskCreatePinnedToCore(bemfaTask, "bemfa", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(cloudTask, "cloud", 16384, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(cloudVideoTask, "cloud_video", 8192, NULL, 2, NULL, 1);

  app_logln("camera: STM32 OV2640 frames over UART");
}

static void app_loop(void) {
  if (!app_wifi_connected()) {
    static uint32_t lastTry = 0;
    if (app_time_ms() - lastTry > 5000) {
      lastTry = app_time_ms();
      app_wifi_reconnect();
    }
  }

  int nc = serverFd >= 0 ? net_server_accept(serverFd) : -1;
  if (nc >= 0)
    addConn(nc);

  for (int i = 0; i < MAX_CONN; i++)
    pollConn(&s_conn[i]);

  /* link debug: rx byte counter, tells a dead wire from a framing issue */
  {
    static uint32_t dbgMs = 0;
    if (app_time_ms() - dbgMs >= 5000) {
      dbgMs = app_time_ms();
      app_logf("link dbg: rx=%lu tx=%lu frames=%lu crcerr=%lu\n",
                    (unsigned long)link_uart_rx_bytes(),
                    (unsigned long)link_uart_tx_bytes(),
                    (unsigned long)link_uart_rx_frames(),
                    (unsigned long)link_uart_rx_errors());
    }
  }

  app_delay_ms(1);
}


void app_main(void) {
  app_init();
  for (;;) {
    app_loop();
  }
}







