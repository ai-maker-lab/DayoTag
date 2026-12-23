"""Host-only actual-header test. No device, SDK build or waveform execution.

Frozen fixtures come from clean CRC 7c6ec3ab and the two report SHA256 values
documented in the header. Only relevant native base rectangles are embedded.
They are independent of the generated header tables, and need no tmp artifacts.
"""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "src" / "micband_epd_fast_ui_masks.h"
before = HEADER.read_bytes()
FIXTURE = json.loads(r'''{"W":"0218000a04000c1600141900926100d1a18060c080b04300b16300c1a080d0a28030c180614300c14200b00180b00180500200c00380e00080300280500300d00180e00280a00200","CHG":"1404000b001982086c80864a0c90c0004c048080c04404004080828800c064836c00807acd38008001440400400084040040c0840c8080c0480cc0c03f8c0c3b002d0c081d00","FULL":"33425009000c9a46c82d000864812cb2c008004014c0400c00001000400400c00840800400800c80827800c004c042c8004004c0410c00c00840c00400c008c0c00c00400480811000c00cc0cee800800c4046cc","ID":"302048c84c4c5c207c6c3000003c3c207c6c08084c4050ec7c6c40c04c4050ec404040c04c4c4ccc7c6c40c04c0c1cec7c6c48c84c0c1cec404040c0404050ec7c6c48c84c4c4cec7c6c40c04c4c4cec4c4c48c84c4c4c203c2c48c80c0c0c0c706808080c0c1ce0706048c8404040c07c6c08080c0c1cec0c0c08080c0c1cec30304cc484cccc30fcfc2020303c3c30fcfc0c04b4c0c0fcfcfc40c0b4c0c0fcc0c040c0b4ccccccfcfc40c0b40c0cfcfcfc4cc4b40c0cfcc0c040c080c0c0fcfcfc4cc4b4ccccfcfcfc40c0b4ccccfccccc4cc4b4cccc303c3c4cc4340c0c0cf0f00c04040c0cf0f0f04cc4b0c0c0c0fcfc0c04340c0cfc0c0c0c04340c0cfc0030cc848080483084fc30202030183084fc0c04a08040fc84fcc080a08040fc80c0c080a08048cc84fcc080a00008fc84fccc84a00008fc80c0c080808040fc84fccc84a08048fc84fcc080a08048fc84cccc84a0804830043ccc842000080c80f00c04000008f080f0cc84a08040c084fc0c04200008fc040c0c04200008fc0008ccc8c8206018800870302020201880084c38e82060588008c8d0e82060588000c0d0e82040488008c8d0e80020588008ccd8e80020588000c0c0c02060588008ccd8e80060588008c8d0e80060588008ccd8e80060180008ccd82800000880086c18080020588008ccd8e020404080084c382800205800080c1828002058","ID_counts":[[19,20,22,23,18,25,27,14,28,26,21,20,18,15,23,18],[22,26,29,29,23,29,32,18,36,33,28,23,20,23,28,20],[14,18,21,21,15,20,23,15,25,22,19,15,13,17,19,14],[16,12,18,18,14,16,18,13,19,17,18,12,13,16,14,11]],"base_W":"111156151151151155155115116115611561511511515511511511511161511151165116165151156115115151115115611511516115511511151151615516151151156151151151151165115115151151116511511615116516115111551516511511651155161151115115511516115151651156115611515161151651161151511515115115151151161515115116515115151161561551115615116151151111111511515115115615651161511516511516515151151151151151115116151151165115111515115615511511151551165115111561","base_charge":"515511651151515516516155611155156155151151161511511651151651156115115515115516115115116511511515155115511515611551651611561511561511511511516115561156115561151561551151551151151651615116115511115611561155151151165156115651111151156151151161115511511511615516515615165116515115111511561151151151115115511615115511511511161115611516511115561115615111161111651161551115511551155115116515115511111151115151156151161151111161161151151111111111156111111115115115115161155111551161151161151165111111151115615115111111161511115115115511116111111151111561111561161511511115611511161155115111111111111115151111511111615111151115111615511115111115115116111111115115111151116115115511","base_ID":"001005165305566551605503655605101100111556500500150650506150650605056655655065101000110010016050560552051100105525563556536055201000010605655005565361501105502556105603565562552005005105205065135655105150655600105655650250010006502506550650506516501100150150105025056051020100150015065506615025165125506550111505165000000000000060500000150155205100635060000000000000000000000150100300000000000000000000000003000300300300000500500005000000003000300300301301500105000510100015001101013000305100001050101161030516030010101605601100010530516101001100100110031010000000005502500000100100651000001105010010000000000000000356500000101205001000500000000000000000000000000015000300"}''')
def cbytes(name, data):
    return "static const uint8_t " + name + "[" + str(len(data)) + "]={" + ",".join(str(v) for v in data) + "};\n"
arrays = "".join(cbytes("f_" + name, bytes.fromhex(FIXTURE[name])) for name in ("W", "CHG", "FULL", "ID", "base_W", "base_charge", "base_ID"))
arrays += cbytes("f_counts", [v for row in FIXTURE["ID_counts"] for v in row])
source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "micband_epd_fast_ui_masks.h"
''' + arrays + r'''
static bool bit(const uint8_t *data, unsigned x, unsigned y,
                unsigned x0, unsigned y0, unsigned width, unsigned height) {
  if (x < x0 || x-x0 >= width || y < y0 || y-y0 >= height) return false;
  const unsigned dx = x-x0;
  return (data[(y-y0)*((width+7u)/8u)+dx/8u] & (0x80u>>(dx%8u))) != 0u;
}
static unsigned base_color(unsigned x, unsigned y) {
  const uint8_t *bytes = NULL;
  unsigned width=0, x0=0, y0=0;
  if (x>=24u && x<42u && y>=192u && y<216u) {
    bytes=f_base_W; x0=24; y0=192; width=18;
  } else if (x>=96u && x<144u && y>=218u && y<232u) {
    bytes=f_base_charge; x0=96; y0=218; width=48;
  } else if (x>=96u && x<144u && y>=113u && y<127u) {
    bytes=f_base_ID; x0=96; y0=113; width=48;
  }
  if (!bytes) return 255u;
  const unsigned xx=x-x0;
  return (bytes[(y-y0)*(width/2u)+xx/2u] >> (xx%2u ? 0u : 4u)) & 15u;
}
static int hex_reference(char c) {
  const char *alphabet="0123456789ABCDEF0123456789abcdef";
  const char *p=strchr(alphabet,c);
  return p && c ? (int)((p-alphabet)%16) : -1;
}
static bool valid_id(const char *id) {
  if (!id || strlen(id)!=4u) return false;
  for (unsigned i=0;i<4u;++i) if (hex_reference(id[i])<0) return false;
  return true;
}
static uint8_t reference(unsigned x,unsigned y,uint8_t charge,bool warning,const char *id) {
  if (x>=240u || y>=240u) return 0;
  uint8_t code=0;
  if (warning && bit(f_W,x,y,24,192,17,24)) code=2;
  if (charge==1u && bit(f_CHG,x,y,104,218,34,14)) { assert(code==0u); code=2; }
  if (charge==2u && bit(f_FULL,x,y,98,218,46,14)) { assert(code==0u); code=2; }
  if (valid_id(id)) {
    const unsigned positions[4]={138,126,113,99};
    for (unsigned slot=0;slot<4u;++slot) {
      const uint8_t *glyph=f_ID+(slot*16u+(unsigned)hex_reference(id[slot]))*8u;
      if (bit(glyph,x,y,positions[slot],119,6,8)) { assert(code==0u); code=1; }
    }
  }
  return code;
}
static unsigned reference_count(uint8_t charge,bool warning,const char *id) {
  unsigned count=warning?122u:0u;
  if (charge==1u) count+=127u;
  if (charge==2u) count+=135u;
  if (valid_id(id)) for (unsigned slot=0;slot<4u;++slot)
    count+=f_counts[slot*16u+(unsigned)hex_reference(id[slot])];
  return count;
}
static void check(uint8_t charge,bool warning,const char *id) {
  unsigned count=0;
  for (unsigned yy=0;yy<242u;++yy) {
    const unsigned y=yy==241u?UINT_MAX:yy;
    uint8_t guarded[242]; memset(guarded,0xa5,sizeof(guarded));
    epd_ui_overlay_row(guarded+1,y,charge,warning,id);
    assert(guarded[0]==0xa5u && guarded[241]==0xa5u);
    for (unsigned x=0;x<240u;++x) {
      const uint8_t actual=guarded[x+1u];
      assert(actual==reference(x,y,charge,warning,id));
      assert(actual<=2u);
      if (actual) {
        const unsigned original=base_color(x,y);
        assert((actual==2u && original==1u) || (actual==1u && original==0u));
        ++count;
      }
    }
  }
  assert(count==reference_count(charge,warning,id));
}
static void test_padding(void) {
  for (unsigned y=0;y<24u;++y) assert((f_W[y*3u+2u]&0x7fu)==0u);
  for (unsigned y=0;y<14u;++y) {
    assert((f_CHG[y*5u+4u]&0x3fu)==0u);
    assert((f_FULL[y*6u+5u]&0x03u)==0u);
  }
  for (unsigned i=0;i<sizeof(f_ID);++i) assert((f_ID[i]&0x03u)==0u);
}
static void test_id_distinct(void) {
  const unsigned required_min[4]={2,3,1,1};
  const unsigned x0[4]={138,126,113,99};
  unsigned minima[4]={999,999,999,999};
  const char *hex="0123456789ABCDEF";
  for (unsigned slot=0;slot<4u;++slot) {
    for (unsigned a=0;a<16u;++a) for (unsigned b=a+1u;b<16u;++b) {
      unsigned distance=0;
      char ida[5]="0000",idb[5]="0000";
      ida[slot]=hex[a]; idb[slot]=hex[b];
      for (unsigned y=119;y<127u;++y) {
        uint8_t aa[240],bb[240];
        epd_ui_overlay_row(aa,y,0,false,ida);
        epd_ui_overlay_row(bb,y,0,false,idb);
        for (unsigned x=x0[slot];x<x0[slot]+6u;++x) distance+=aa[x]!=bb[x];
      }
      if (distance<minima[slot]) minima[slot]=distance;
    }
    assert(minima[slot]==required_min[slot]);
  }
}
int main(void) {
  assert(EPD_UI_REQUIRED_BASE_CRC32==UINT32_C(0x7c6ec3ab));
  assert(EPD_UI_CHARGE_NONE==0u && EPD_UI_CHARGE_CHG==1u && EPD_UI_CHARGE_FULL==2u);
  assert(EPD_UI_WARNING_PIXELS==122u && EPD_UI_CHG_PIXELS==127u && EPD_UI_FULL_PIXELS==135u);
  test_padding();
  const uint8_t charges[]={0,1,2,255};
  const char *cases[]={NULL,"","1","0123","ABCD","abcd","F00D","12345","12?4","0x12","GGGG"};
  for (unsigned c=0;c<sizeof(charges);++c) for (unsigned warning=0;warning<2u;++warning) {
    for (unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);++i) check(charges[c],warning!=0u,cases[i]);
    const char *hex="0123456789ABCDEF";
    for (unsigned d=0;d<16u;++d) {
      char repeated[5]={hex[d],hex[d],hex[d],hex[d],0};
      check(charges[c],warning!=0u,repeated);
    }
  }
  test_id_distinct();
  puts("PASS actual fast-ui header: W122 CHG127 FULL135; all 64 ID masks; all overlay combinations; native 180/MSB; frozen base-color admission; outside KEEP; canaries; invalid input; ID actual-frame separation 2/3/1/1");
  puts("HOST ONLY: candidate dark W/charge and pale ID. No yellow, optical, waveform, ghosting or driver-restoration acceptance.");
  return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="epd-fast-ui-host-") as tmp:
    cfile,binary=Path(tmp)/"check.c",Path(tmp)/"check"
    cfile.write_text(source)
    command=[os.environ.get("CC") or "cc","-std=c11","-Wall","-Wextra","-Werror","-Wpedantic","-O1","-g","-fsanitize=address,undefined","-fno-omit-frame-pointer","-I",str(ROOT/"src"),str(cfile),"-o",str(binary)]
    print("compile:"," ".join(command),flush=True)
    subprocess.run(command,check=True)
    env=os.environ.copy()
    env["ASAN_OPTIONS"]="halt_on_error=1:abort_on_error=1"
    env["UBSAN_OPTIONS"]="halt_on_error=1:print_stacktrace=1"
    subprocess.run([str(binary)],check=True,env=env)
assert HEADER.read_bytes()==before,"header changed during check; rerun"
print("header_sha256:",hashlib.sha256(before).hexdigest())
print("test_sha256:",hashlib.sha256(Path(__file__).read_bytes()).hexdigest())

