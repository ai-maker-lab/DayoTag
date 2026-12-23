"""Actual SDK package/header/copy/metadata functions with injected storage errors."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile
sdk = Path(sys.argv[1])
ctrl = (sdk / "middleware/dfu/dfu_ctrl.c").read_text()
install = (sdk / "middleware/dfu/dfu_install.c").read_text()
def function(source, name):
    return re.search(r'(?:static )?(?:dfu_package_install_packet_t \*|int |uint8_t |void )' + name + r'\([^;{}]*\)\s*\{[\s\S]*?\n\}', source).group(0)
fixture = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define PKG_USING_FLASHDB 1
#define DFU_DECOMPRESS_USING_SOFTWARE 1
#define DFU_DECOM_OK 0
#define DFU_FLAG_ENC 1
#define RT_ASSERT(x) assert(x)
#define DFU_DOWNLOAD_REGION_START_ADDR 0x1000u
#define DFU_DOWNLOAD_REGION_SIZE 8192u
#define DFU_INFO_REGION_START_ADDR 0x9000u
#define FLASH_UNINIT_32 UINT32_MAX
#define SEC_CONFIG_MAGIC 0x12345678u
enum { DFU_ERR_NO_ERR=0,DFU_ERR_GENERAL_ERR=1,DFU_ERR_FLASH=3,
 DFU_FLASH_TYPE_NOR=1,DFU_PACKAGE_INSTALL=0x7f,DFU_PACKAGE_INSTALL_FINISH=0x3f,
 PACKAGE_INSTALL_TYPE_IMAGE=0,PACKAGE_INSTALL_TYPE_OTA_MANAGER=1,DFU_IMG_ID_OTA_MANAGER=2,
 DFU_CTRL_PACKAGE_INSTALL=3,DFU_CTRL_PACKAGE_INSTALL_PREPARE=4,
 RTC_BAKCUP_OTA_FORCE_MODE=1,DFU_FORCE_MODE_REBOOT_TO_USER=2,
 DFU_FORCE_MODE_REBOOT_TO_PACKAGE_OTA_MANAGER=3,FDB_NO_ERR=0,DFU_DOWNLOAD_ENV=1 };
typedef struct { uint32_t state,all_length,all_count,crc,current_count; } dfu_download_progress_t;
typedef struct { dfu_download_progress_t prog; } dfu_ctrl_env_t;
typedef struct { uint32_t magic;uint8_t version,install_state;uint16_t image_count;uint32_t crc;uint8_t image_info[0]; } dfu_package_install_packet_t;
typedef struct { uint8_t id,flag;uint32_t offset,len; } dfu_package_image_info_t;
typedef struct { uint8_t flag,img_id;uint32_t length; } dfu_image_header_int_t;
typedef struct { uint32_t magic;uint8_t version,install_state; } dfu_install_info;
static dfu_ctrl_env_t env;
static uint8_t stage[8192],target[4096];
static int reads,fail_read,fail_erase,fail_write,fail_target_read,corrupt_target;
static int fail_metadata_write,fail_metadata_read,corrupt_metadata,image_fail;
static int rtc_flag,reboots,image_calls,allocations,fail_alloc;
static uint8_t g_is_nand_flash;
typedef uint32_t uLong; // target ABI's zlib size, not the host's unsigned long
static int uncompress2(uint8_t*out,uLong*n,uint8_t*in,uLong*in_len) {
 (void)in;(void)in_len;memset(out,0x55,*n);return 0;
}
static void dfu_encrypt_packet(dfu_image_header_int_t*h,uint32_t o,uint8_t*p,uint32_t n,uint8_t*k) {
 (void)h;(void)o;(void)p;(void)n;(void)k;
}
static void host_log(const char*s,...) { (void)s; }
#define LOG_I(...) host_log(__VA_ARGS__)
#define LOG_E(...) host_log(__VA_ARGS__)
#define LOG_W(...) host_log(__VA_ARGS__)
static void*host_malloc(size_t size) { allocations++;return fail_alloc==allocations?NULL:malloc(size); }
#define malloc host_malloc
static dfu_ctrl_env_t*dfu_ctrl_get_env(void) { return &env; }
static int8_t dfu_get_flash_type(uint32_t a) { (void)a;return DFU_FLASH_TYPE_NOR; }
static int dfu_flash_read(uint32_t a,uint8_t*p,int n) {
 reads++;if(reads==fail_read)return -1;
 assert(a>=0x1000 && a+(unsigned)n<=0x3000);memcpy(p,stage+a-0x1000,n);return 0;
}
static int dfu_flash_write(uint32_t a,uint8_t*p,int n) {
 if(fail_write) { return -1; }
 assert(a>=0x1000 && a+(unsigned)n<=0x3000);memcpy(stage+a-0x1000,p,n);return 0;
}
static int dfu_flash_erase(uint32_t a,int n) { (void)a;(void)n;return fail_erase?-1:0; }
static int dfu_packet_erase_flash(dfu_image_header_int_t*h,uint32_t o,uint32_t n) {
 (void)h;(void)o;assert(n<=sizeof(target));if(fail_erase)return -1;memset(target,0xff,n);return 0;
}
static int dfu_packet_write_flash(dfu_image_header_int_t*h,uint32_t o,uint8_t*p,uint32_t n) {
 (void)h;if(fail_write)return -1;memcpy(target+o,p,n);return 0;
}
static int dfu_packet_read_flash(dfu_image_header_int_t*h,uint32_t o,uint8_t*p,uint32_t n) {
 (void)h;if(fail_target_read)return -1;memcpy(p,target+o,n);if(corrupt_target)p[0]^=1;return 0;
}
static uint32_t crc32_update(uint32_t c,const uint8_t*p,uint32_t n) { while(n--)c=c*33u+*p++;return c; }
static void HAL_Set_backup(int reg,int value) { (void)reg;rtc_flag=value; }
static void HAL_PMU_Reboot(void) { reboots++; }
static int dfu_install_metadata_store(dfu_ctrl_env_t*e);
struct fdb_blob {void*buffer;size_t size;};
static int p_dfu_db;
static dfu_download_progress_t stored;
static struct fdb_blob*fdb_blob_make(struct fdb_blob*b,void*p,size_t n) { b->buffer=p;b->size=n;return b; }
static int fdb_kv_set_blob(int db,int key,struct fdb_blob*b) {
 (void)db;(void)key;if(fail_metadata_write)return -1;assert(b->size==sizeof(stored));memcpy(&stored,b->buffer,b->size);return 0;
}
static size_t fdb_kv_get_blob(int db,int key,struct fdb_blob*b) {
 (void)db;(void)key;if(fail_metadata_read)return 0;memcpy(b->buffer,&stored,b->size);if(corrupt_metadata)((uint8_t*)b->buffer)[0]^=1;return b->size;
}
static int dfu_package_copy_checked(uint8_t,uint32_t,uint32_t);
static int dfu_image_install_flash_package(dfu_ctrl_env_t*e,uint8_t id,uint32_t length,uint32_t offset,uint8_t flag) {
 (void)e;(void)flag;image_calls++;return image_fail?-1:dfu_package_copy_checked(id,length,offset);
}
'''
production = '\n'.join([function(install,'dfu_decompress'), function(install,'dfu_package_copy_checked')] +
 [function(ctrl, name) for name in ['dfu_package_header_alloc','dfu_package_header_free',
 'dfu_install_flag_update','dfu_package_install','dfu_install_metadata_store','dfu_package_install_set']])
tests = r'''
static void reset(uint8_t id) {
 memset(stage,0xff,sizeof(stage));memset(target,0,sizeof(target));
 reads=fail_read=fail_erase=fail_write=fail_target_read=corrupt_target=0;
 fail_metadata_write=fail_metadata_read=corrupt_metadata=image_fail=0;
 rtc_flag=reboots=image_calls=allocations=fail_alloc=0;
 env.prog=(dfu_download_progress_t){1,3018,2,0,2};
 uint32_t magic=SEC_CONFIG_MAGIC,n=3000;uint16_t count=1;
 memcpy(stage,&magic,4);stage[4]=0;memcpy(stage+6,&count,2);stage[12]=id;stage[13]=0;
 memcpy(stage+14,&n,4);for(unsigned i=18;i<3018;i++)stage[i]=(uint8_t)i;
 uint32_t crc=crc32_update(UINT32_MAX,stage+18,3000);memcpy(stage+8,&crc,4);
}
int main(void) {
 reset(2);assert(dfu_package_install_set()==0 && rtc_flag==3 && !reboots);
 assert(env.prog.state==DFU_CTRL_PACKAGE_INSTALL_PREPARE && !memcmp(target,stage+18,3000));
 for(int fail=0;fail<9;fail++) {
  reset(2);switch(fail) {
   case 0:fail_read=5;break; // full payload CRC read fails
   case 1:fail_erase=1;break;case 2:fail_write=1;break;
   case 3:fail_target_read=1;break;case 4:corrupt_target=1;break;
   case 5:fail_metadata_write=1;break;case 6:fail_metadata_read=1;break;
   case 7:corrupt_metadata=1;break;case 8:image_fail=1;break;
  }
  assert(dfu_package_install_set()!=0 && !rtc_flag && !reboots && env.prog.state==1);
 }
 // Short/cross-package metadata must not consume previous bytes after the file.
 reset(2);env.prog.all_length--;assert(!dfu_package_header_alloc(0x1000));
 reset(2);env.prog.all_length++;assert(!dfu_package_header_alloc(0x1000));
 reset(2);stage[6]=0;assert(!dfu_package_header_alloc(0x1000));
 reset(2);stage[6]=255;stage[7]=1;assert(!dfu_package_header_alloc(0x1000));
 for(int n=1;n<=5;n++) { reset(2);fail_alloc=n;assert(dfu_package_install_set()!=0 && !rtc_flag); }
 // Installer must not reboot into a partial/corrupt HCPU image.
 reset(0);image_fail=1;assert(dfu_package_install(PACKAGE_INSTALL_TYPE_IMAGE)!=0);
 assert(!reboots && !rtc_flag && stage[5]==DFU_PACKAGE_INSTALL);
 reset(0);fail_write=1;assert(dfu_package_install(PACKAGE_INSTALL_TYPE_IMAGE)!=0 && !reboots);
 reset(0);assert(dfu_package_install(PACKAGE_INSTALL_TYPE_IMAGE)==0);
 assert(reboots==1 && rtc_flag==2 && stage[5]==DFU_PACKAGE_INSTALL_FINISH);
 reset(0);fail_metadata_write=1;assert(dfu_package_install(PACKAGE_INSTALL_TYPE_IMAGE)!=0);
 assert(!reboots && !rtc_flag);
 // Actual compressed writer propagates both NOR and page-wise NAND write errors.
 for(int nand=0;nand<=1;nand++) {
  reset(0);g_is_nand_flash=(uint8_t)nand;dfu_image_header_int_t h={0};
  uint8_t out[100],in[10];uint32_t n=100,in_n=10,total=100,offset=0;
  fail_write=1;assert(dfu_decompress(&h,NULL,out,&n,in,&in_n,&total,&offset)!=0);
  assert(total==100 && offset==0);
  fail_write=0;assert(!dfu_decompress(&h,NULL,out,&n,in,&in_n,&total,&offset));
  assert(total==0 && offset==100);
 }
 puts("OTA_METADATA_PRODUCTION_HOST_PASS (actual header/CRC/copy-readback/metadata/bootflag failures; hardware recovery pending)");
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-ota-metadata-host-") as tmp:
    path = Path(tmp)
    (path/'test.c').write_text(fixture+production+tests)
    subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',str(path/'test.c'),'-o',str(path/'test')],check=True)
    subprocess.run([str(path/'test')],check=True)
