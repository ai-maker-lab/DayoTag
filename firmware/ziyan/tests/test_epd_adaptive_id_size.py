"""Actual-header ID size/endpoint/reservation host test; never opens a device.

Optional first argument is an existing 28800-byte clean native4bpp fixture.
Generated C, before/after buffers, metrics and a reservation preview stay in a
new temporary directory. Optical colour, ghosting and readability are not
proved by this test. No production charger, waveform or platform is compiled.
"""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import zlib

SRC = Path(__file__).resolve().parents[1] / "src"
HEADERS = [SRC / "micband_epd_adaptive_glyphs.h", SRC / "micband_epd_adaptive_policy.h"]
before = {p: p.read_bytes() for p in HEADERS}
base_path = Path(sys.argv[1]) if len(sys.argv) > 1 else None
base_arg = str(base_path) if base_path and base_path.is_file() else "-"
outdir = Path(tempfile.mkdtemp(prefix="epd-id-size-host-"))

C = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "micband_epd_adaptive_policy.h"

static const uint8_t hex_rows[16][7]={
 {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{31,2,4,2,1,17,14},
 {2,6,10,18,31,2,2},{31,16,30,1,1,17,14},{6,8,16,30,17,17,14},{31,1,2,4,8,8,8},
 {14,17,17,14,17,17,14},{14,17,17,15,1,2,12},{14,17,17,31,17,17,17},
 {30,17,17,30,17,17,30},{14,17,16,16,16,17,14},{30,17,17,17,17,17,30},
 {31,16,16,30,16,16,31},{31,16,16,30,16,16,16}
};
static uint8_t oracle[57600],oracle_cells[57600];
static uint8_t base[28800],prepared[28800],shown[28800],restored[28800];
static unsigned get(const uint8_t *p,unsigned n) {return (p[n/2u]>>(n%2u?0u:4u))&15u;}
static void put(uint8_t *p,unsigned n,unsigned color) {
 const unsigned shift=n%2u?0u:4u;
 p[n/2u]=(uint8_t)((p[n/2u]&(uint8_t)~(15u<<shift))|(color<<shift));
}
static void stamp(const uint8_t rows[7],unsigned x,unsigned y,unsigned w,unsigned h,unsigned slot,uint8_t kind) {
 for(unsigned r=0;r<7u;++r)for(unsigned c=0;c<5u;++c)if(rows[r]&(16u>>c))
  for(unsigned yy=r*h/7u;yy<(r+1u)*h/7u;++yy)
   for(unsigned xx=c*w/5u;xx<(c+1u)*w/5u;++xx) {
    const unsigned i=(y+yy)*240u+x+xx;assert(oracle[i]==0u);
    oracle[i]=kind;oracle_cells[i]=(uint8_t)(slot*35u+r*5u+c+1u);
   }
}
static void stamp_centered(const uint8_t rows[7],unsigned x,unsigned y,unsigned w,unsigned h,unsigned slot,uint8_t kind) {
 /* Independent forward rounded boundaries, not the implementation's inverse. */
 for(unsigned r=0;r<7u;++r)for(unsigned c=0;c<5u;++c)if(rows[r]&(16u>>c))
  for(unsigned yy=(r*h+3u)/7u;yy<((r+1u)*h+3u)/7u;++yy)
   for(unsigned xx=(c*w+2u)/5u;xx<((c+1u)*w+2u)/5u;++xx) {
    const unsigned i=(y+yy)*240u+x+xx;assert(oracle[i]==0u);
    oracle[i]=kind;oracle_cells[i]=(uint8_t)(slot*35u+r*5u+c+1u);
   }
}
static void stamp_id(const uint8_t rows[7],unsigned x,unsigned slot) {
 /* Independent forward X-rounded/Y-floor cell boundaries. */
 for(unsigned r=0;r<7u;++r)for(unsigned c=0;c<5u;++c)if(rows[r]&(16u>>c))
  for(unsigned yy=r*15u/7u;yy<(r+1u)*15u/7u;++yy)
   for(unsigned xx=(c*11u+2u)/5u;xx<((c+1u)*11u+2u)/5u;++xx) {
    const unsigned i=(110u+yy)*240u+x+xx;assert(oracle[i]==0u);
    oracle[i]=3u;oracle_cells[i]=(uint8_t)(slot*35u+r*5u+c+1u);
   }
}
static void geometry(void) {
 assert(EPD_ADAPTIVE_WARNING_X==201u && EPD_ADAPTIVE_WARNING_Y==27u);
 assert(EPD_ADAPTIVE_WARNING_WIDTH==14u && EPD_ADAPTIVE_WARNING_HEIGHT==19u);
 assert(EPD_ADAPTIVE_ID_INK_X==93u && EPD_ADAPTIVE_ID_INK_Y==110u);
 assert(EPD_ADAPTIVE_ID_INK_WIDTH==53u && EPD_ADAPTIVE_ID_INK_HEIGHT==15u);
 assert(EPD_ADAPTIVE_ID_GLYPH_WIDTH==11u && EPD_ADAPTIVE_ID_GLYPH_HEIGHT==15u);
 assert(EPD_ADAPTIVE_ID_GLYPH_STRIDE==14u && EPD_ADAPTIVE_ID_MASK_BYTES==28u);
 assert(EPD_ADAPTIVE_ID_GLYPH_STRIDE>=EPD_ADAPTIVE_ID_GLYPH_WIDTH+2u);
 assert(2u*EPD_ADAPTIVE_ID_INK_X+EPD_ADAPTIVE_ID_INK_WIDTH-1u==238u);
 assert(2u*EPD_ADAPTIVE_ID_INK_Y+EPD_ADAPTIVE_ID_INK_HEIGHT-1u==234u);
 const uint8_t W[7]={17,17,17,21,21,21,10},H[7]={17,17,17,31,17,17,17};
 const uint8_t G[7]={14,17,16,23,17,17,14},U[7]={17,17,17,17,17,17,14};
 const uint8_t L[7]={16,16,16,16,16,16,31};
 const char *alphabet="0123456789ABCDEF";
 for(unsigned value=0;value<16u;++value)for(unsigned charge=0;charge<3u;++charge) {
  char id[5]={alphabet[value],alphabet[value],alphabet[value],alphabet[value],0};
  memset(oracle,0,sizeof(oracle));memset(oracle_cells,0,sizeof(oracle_cells));
  if(charge==1u) {stamp(hex_rows[12],102,8,10,14,0,1);stamp(H,114,8,10,14,1,1);stamp(G,126,8,10,14,2,1);}
  if(charge==2u) {stamp(hex_rows[15],96,8,10,14,0,1);stamp(U,108,8,10,14,1,1);stamp(L,120,8,10,14,2,1);stamp(L,132,8,10,14,3,1);}
  stamp_centered(W,201u,27u,14u,19u,0u,2u);
  for(unsigned slot=0;slot<4u;++slot)stamp_id(hex_rows[value],93u+14u*slot,slot);
  for(unsigned y=109;y<126u;++y)for(unsigned x=92;x<147u;++x) {
   if(oracle[y*240u+x]==3u)continue;
   bool adjacent=false;
   for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
    if(oracle[(unsigned)((int)y+dy)*240u+(unsigned)((int)x+dx)]==3u)adjacent=true;
   if(adjacent)oracle[y*240u+x]=4;
  }
  unsigned counts[5]={0};
  for(unsigned y=0;y<240u;++y)for(unsigned x=0;x<240u;++x) {
   const unsigned i=y*240u+x;
   assert(epd_adaptive_intent(x,y,(uint8_t)charge,true,id)==oracle[i]);
   assert(epd_adaptive_cell(x,y,(uint8_t)charge,true,id)==oracle_cells[i]);
   ++counts[oracle[i]];
  }
  assert(counts[1]==(charge==1u?188u:charge==2u?204u:0u));assert(counts[2]==130u);
 }
 const char *bad[]={NULL,"","1","01234","01?3"};
 for(unsigned k=0;k<sizeof(bad)/sizeof(bad[0]);++k)
  for(unsigned y=109;y<126u;++y)for(unsigned x=92;x<147u;++x)
   assert(epd_adaptive_intent(x,y,0,false,bad[k])==0u);
 assert(epd_adaptive_intent(UINT_MAX,UINT_MAX,2,true,"ABCD")==0u);
 unsigned minimum=UINT_MAX;
 for(unsigned slot=0;slot<4u;++slot)for(unsigned a=0;a<16u;++a)for(unsigned b=a+1u;b<16u;++b) {
  char aa[5]="0000",bb[5]="0000";aa[slot]=alphabet[a];bb[slot]=alphabet[b];unsigned distance=0;
  for(unsigned y=110;y<125u;++y)for(unsigned x=93u+slot*14u;x<104u+slot*14u;++x)
   distance+=(epd_adaptive_intent(x,y,0,false,aa)==3u)!=(epd_adaptive_intent(x,y,0,false,bb)==3u);
  assert(distance>0);if(distance<minimum)minimum=distance;
 }
 printf("geometry64hex_min_ink_distance=%u\n",minimum);
}
static void check_rows(const uint8_t *p,const EpdAdaptiveStyle *style) {
 const char *ids[]={NULL,"0123","4567","89AB","CDEF","abcd","F00D","12?4"};
 for(unsigned charge=0;charge<3u;++charge)for(unsigned warning=0;warning<2u;++warning)
  for(unsigned z=0;z<sizeof(ids)/sizeof(ids[0]);++z) {
   memcpy(shown,p,sizeof(shown));memcpy(restored,p,sizeof(restored));
   for(unsigned y=0;y<240u;++y) {
    uint8_t guard[242];memset(guard,0xa5,sizeof(guard));
    epd_adaptive_row(guard+1,p,y,(uint8_t)charge,warning!=0u,ids[z],style);
    assert(guard[0]==0xa5u&&guard[241]==0xa5u);
    for(unsigned x=0;x<240u;++x) {
     const unsigned n=y*240u+x,c=get(p,n),code=guard[x+1u];assert(code<=2u);
     if(!code)continue;
     const unsigned kind=epd_adaptive_intent(239u-x,239u-y,(uint8_t)charge,warning!=0u,ids[z]);
     assert(kind!=0u && c<=1u);
     assert((code==2u&&c==1u)||(code==1u&&c==0u));
     if(kind==4u)assert(style->outline_areas&EPD_ADAPTIVE_AREA_ID);
     put(shown,n,code==2u?0u:1u);
     /* Exact logical restore uses the saved base, not white fill. This is not
      * a driver/waveform restore test. */
     put(restored,n,c);
    }
   }
   assert(memcmp(restored,p,sizeof(restored))==0);
   for(unsigned n=0;n<57600u;++n)if(get(shown,n)!=get(p,n))assert(get(p,n)<=1u&&get(shown,n)<=1u);
  }
}
static unsigned reservation(const char *name,const uint8_t *input,bool dump,const char *outpath) {
 memcpy(prepared,input,sizeof(prepared));
 assert(epd_adaptive_prepare_base(prepared,false)==0u&&memcmp(prepared,input,sizeof(prepared))==0);
 EpdAdaptiveStyle initial=epd_adaptive_style(input);
 const unsigned claimed=epd_adaptive_prepare_base(prepared,true);
 EpdAdaptiveStyle after=epd_adaptive_style(prepared);
 unsigned count=0,regions[3]={0},from[7]={0},to[2]={0};
 unsigned minx=240,miny=240,maxx=0,maxy=0;
 for(unsigned n=0;n<57600u;++n) {
  const unsigned old=get(input,n),now=get(prepared,n);if(old==now)continue;
  const unsigned x=239u-n%240u,y=239u-n/240u;
  const uint8_t area=epd_adaptive_potential(x,y);assert(area==1u||area==2u||area==4u);
  assert(old>1u&&now<=1u);assert(now==epd_adaptive_reserve_endpoint((uint8_t)old));
  assert(!(initial.admitted&area)&&(after.admitted&area));
  assert(epd_adaptive_reserve_support(x,y,area,true));
  assert(old<7u);++count;++from[old];++to[now];++regions[area==1u?0u:area==2u?1u:2u];
  if(x<minx)minx=x;if(x>maxx)maxx=x;if(y<miny)miny=y;if(y>maxy)maxy=y;
 }
 assert(count==claimed&&count<=EPD_ADAPTIVE_RESERVE_MAX_PIXELS);
 assert(regions[2]<=EPD_ADAPTIVE_RESERVE_ID_MAX_PIXELS);
 assert(after.valid);
 check_rows(prepared,&after);
 printf("RESULT {\"name\":\"%s\",\"before_admitted\":%u,\"after_admitted\":%u,\"dark\":%u,\"outline\":%u,\"modified\":%u,\"regions\":[%u,%u,%u],\"from_palette\":[%u,%u,%u,%u,%u,%u,%u],\"to_bw\":[%u,%u],\"id_distance\":[%u,%u,%u,%u],\"box\":[%u,%u,%u,%u]}\n",
 name,initial.admitted,after.admitted,after.dark_areas,after.outline_areas,count,
 regions[0],regions[1],regions[2],from[0],from[1],from[2],from[3],from[4],from[5],from[6],to[0],to[1],
 after.id_min_distance[0],after.id_min_distance[1],after.id_min_distance[2],after.id_min_distance[3],
 count?minx:0u,count?miny:0u,count?maxx-minx+1u:0u,count?maxy-miny+1u:0u);
 if(dump) {FILE *fp=fopen(outpath,"wb");assert(fp);assert(fwrite(prepared,1,sizeof(prepared),fp)==sizeof(prepared));assert(fclose(fp)==0);}
 return count;
}
static uint32_t fixture_crc(const uint8_t *p,unsigned n) {
 uint32_t crc=~0u;
 for(unsigned i=0;i<n;++i){crc^=p[i];for(unsigned b=0;b<8u;++b)crc=(crc>>1)^(0xedb88320u&(0u-(crc&1u)));}
 return ~crc;
}
static void dog_sparse_id(EpdAdaptiveStyle *style) {
 /* Independent model of the dog-only fixed gate, not a driver-I/O test. */
 const unsigned anchors[4]={27746u,27732u,27704u,27943u};
 for(unsigned i=0;i<4u;++i) {
  const unsigned p=anchors[i];assert(((p/240u+p%240u)&1u)==1u);
  assert(get(base,p)==1u);
 }
 unsigned raw_total=0,selected_total=0;
 for(unsigned slot=0;slot<4u;++slot) {
  uint8_t masks[16][EPD_ADAPTIVE_ID_MASK_BYTES];
  for(unsigned value=0;value<16u;++value) {
   char id[5]="0000";id[slot]="0123456789ABCDEF"[value];
   assert(epd_adaptive_inspect(base,style,2u,slot,92u+slot*14u,109u,
       13u,17u,0u,false,id,masks[value]));
   for(unsigned at=0;at<13u*17u;++at) {
    const uint8_t bit=(uint8_t)(1u<<(at&7u));
    if(!(masks[value][at/8u]&bit))continue;
    ++raw_total;
    const unsigned nx=239u-(92u+slot*14u+at%13u),ny=239u-(109u+at/13u);
    const unsigned p=ny*240u+nx;
    bool keep=((nx+ny)&1u)==0u;
    for(unsigned i=0;i<4u;++i)if(p==anchors[i])keep=true;
    if(keep)++selected_total;else masks[value][at/8u]&=(uint8_t)~bit;
   }
  }
  unsigned minimum=UINT_MAX;
  for(unsigned a=0;a<16u;++a)for(unsigned b=a+1u;b<16u;++b) {
   const unsigned d=epd_adaptive_mask_distance(masks[a],masks[b]);
   if(d<minimum)minimum=d;
  }
  assert(minimum==6u);
 }
 assert(raw_total==3666u&&selected_total==1843u);
 puts("dog ID fixed even+4 eligible anchors: 64 glyphs, distance6 each slot, 1843/3666 selected PASS");
}
int main(int argc,char **argv) {
 assert(argc==3);geometry();
 const unsigned colors[]={0,1,2,3,5,6};
 for(unsigned i=0;i<sizeof(colors)/sizeof(colors[0]);++i) {
  const unsigned color=colors[i];memset(base,(int)(color*17u),sizeof(base));
  EpdAdaptiveStyle s=epd_adaptive_style(base);
  assert(s.valid);
  if(color<=1u) {
   assert(s.admitted==7u);assert(color==1u?s.dark_areas==7u:s.dark_areas==0u);
   assert(s.outline_areas==EPD_ADAPTIVE_AREA_ID);
   if(color==1u)assert(epd_adaptive_drive(1u,EPD_ADAPTIVE_ID_INK,&s)==epd_adaptive_drive(1u,EPD_ADAPTIVE_WARNING_INK,&s));
   if(color==1u)assert(epd_adaptive_drive(0u,EPD_ADAPTIVE_ID_OUTLINE,&s)==1u);
   EpdAdaptiveStyle noedge=s;noedge.outline_areas=0u;
   assert(epd_adaptive_drive(0u,EPD_ADAPTIVE_ID_OUTLINE,&noedge)==0u);
   assert(epd_adaptive_drive(1u,EPD_ADAPTIVE_ID_INK,&noedge)==epd_adaptive_drive(1u,EPD_ADAPTIVE_ID_INK,&s));
  } else assert(s.admitted==0u);
  check_rows(base,&s);char name[16];(void)snprintf(name,sizeof(name),"uniform_%u",color);
  const unsigned modified=reservation(name,base,false,argv[2]);
  if(color>1u) {
   /* Saturated ID must roll back; CHG and small W use 158 + 55 points. */
   assert(modified==213u);
   const EpdAdaptiveStyle limited=epd_adaptive_style(prepared);
   assert(limited.admitted==3u);
   for(unsigned y=EPD_ADAPTIVE_ID_Y;y<EPD_ADAPTIVE_ID_Y+EPD_ADAPTIVE_ID_HEIGHT;++y)
    for(unsigned x=EPD_ADAPTIVE_ID_X;x<EPD_ADAPTIVE_ID_X+EPD_ADAPTIVE_ID_WIDTH;++x)
     assert(epd_adaptive_base_color(prepared,x,y)==color);
  }
 }
 /* Invalid native palette fails closed without cosmetically changing base. */
 memset(base,0x44,sizeof(base));EpdAdaptiveStyle invalid=epd_adaptive_style(base);assert(!invalid.valid);
 assert(epd_adaptive_prepare_base(base,true)==0u);for(unsigned i=0;i<sizeof(base);++i)assert(base[i]==0x44u);
 if(strcmp(argv[1],"-")!=0) {
  FILE *fp=fopen(argv[1],"rb");assert(fp);assert(fread(base,1,sizeof(base),fp)==sizeof(base));assert(fgetc(fp)==EOF);assert(fclose(fp)==0);
  const uint32_t crc=fixture_crc(base,sizeof(base));
  if(crc==0x7c6ec3abu || crc==0xa585735au || crc==0xcc1d0563u) {
   /* Accepted wallpapers must remain directly admitted, not be rescued
    * by preparation that would invalidate their known-frame policies. */
   const EpdAdaptiveStyle direct=epd_adaptive_style(base);
   assert(direct.valid&&direct.admitted==7u&&direct.dark_areas==7u);
   unsigned white=0,even=0;
   for(unsigned y=0;y<240u;++y) {
    uint8_t row[240];epd_adaptive_row(row,base,y,0u,true,NULL,&direct);
    for(unsigned x=0;x<240u;++x)if(row[x]) {
     assert(row[x]==2u);++white;even+=((x+y)&1u)==0u;
    }
   }
   if(crc==0x7c6ec3abu) {
    const uint16_t expected_distances[4]={9u,10u,6u,7u};
    for(unsigned s=0;s<4u;++s)assert(direct.id_min_distance[s]==expected_distances[s]);
    assert(white==77u);
   } else if(crc==0xa585735au) {
    /* The pilot parity mask applies only when this exact dog CRC is preserved. */
    assert(white==105u&&even==53u);
    const uint16_t expected_distances[4]={10u,11u,12u,9u};
    for(unsigned s=0;s<4u;++s)assert(direct.id_min_distance[s]==expected_distances[s]);
    EpdAdaptiveStyle inspected=direct;dog_sparse_id(&inspected);
   } else {
    const uint16_t expected_distances[4]={6u,9u,6u,8u};
    for(unsigned s=0;s<4u;++s)assert(direct.id_min_distance[s]==expected_distances[s]);
   }
   memcpy(prepared,base,sizeof(prepared));
   assert(epd_adaptive_prepare_base(prepared,true)==0u);
   assert(memcmp(prepared,base,sizeof(prepared))==0);
  }
  (void)reservation("real_fixture",base,true,argv[2]);
 }
 puts("PASS actual headers: shrink/center/font/outline; dark-W-equivalent ID core on white; pale fallback on black; 6 palette cases; endpoint-only rows; opt-in bounded reservation + failed-area rollback + no new yellow; logical saved-base restore");
 puts("HOST ONLY: no physical legibility, yellow-edge diagnosis, driver cleanup, optical restoration or waveform acceptance");
 return 0;
}
'''

cfile = outdir / "check.c"
cfile.write_text(C)
command = ["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-O1", "-g", "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-I", str(SRC), str(cfile), "-o", str(outdir / "check")]
print("compile:", " ".join(command), flush=True)
subprocess.run(command, check=True)
env = os.environ.copy()
env["ASAN_OPTIONS"] = "halt_on_error=1:abort_on_error=1"
env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1"
result = subprocess.run([str(outdir / "check"), base_arg, str(outdir / "prepared.native4bpp")], text=True, capture_output=True, env=env)
print(result.stdout)
if result.returncode:
    print(result.stderr)
result.check_returncode()
records = [json.loads(line[7:]) for line in result.stdout.splitlines() if line.startswith("RESULT ")]
report = {"scope": "HOST_ONLY_NO_DEVICE", "source_sha256": {p.name: hashlib.sha256(data).hexdigest() for p, data in before.items()}, "records": records}
if base_path is not None and base_path.is_file():
    original = base_path.read_bytes()
    report["fixture"] = {"path": str(base_path), "crc32": f"{zlib.crc32(original):08x}", "sha256": hashlib.sha256(original).hexdigest()}
    # This deterministic diagnostic visualization changes no user file.
    from PIL import Image, ImageDraw
    def pixels(raw):
        return [v for b in raw for v in (b >> 4, b & 15)][::-1]
    a, b = pixels(original), pixels((outdir / "prepared.native4bpp").read_bytes())
    palette = {0:(0,0,0),1:(255,255,255),2:(255,255,0),3:(255,0,0),5:(0,0,255),6:(0,255,0)}
    sheet = Image.new("RGB", (1440, 510), "#eeeeee")
    draw = ImageDraw.Draw(sheet)
    for j, (values, title) in enumerate([(a,"Original palette"),(b,"Prepared palette"),(None,"Modified points only (magenta)")]):
        im = Image.new("RGB", (240,240))
        im.putdata([palette[v] for v in values] if values is not None else [(255,0,255) if x != y else (238,238,238) for x,y in zip(a,b)])
        sheet.paste(im.resize((480,480),Image.Resampling.NEAREST),(j*480,30))
        draw.text((j*480+8,8),title,fill="black")
    sheet.save(outdir / "reservation-shape.png")
(outdir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
for p,data in before.items():
    assert p.read_bytes() == data, f"source changed during testing: {p}"
    print(p.name, hashlib.sha256(data).hexdigest())
print("test_sha256", hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
print("evidence", outdir)
