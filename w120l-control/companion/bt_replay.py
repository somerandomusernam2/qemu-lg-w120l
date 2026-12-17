"""Exercise the controller parser and DMA against the release firmware HCD stream."""
from pathlib import Path
from fs import lookup
import subprocess
here=Path(__file__).resolve().parent
controller=here/'msm_bcm4343.inc'
if not controller.exists():
    controller=here.parents[1]/'qemu'/'hw'/'arm'/'msm_bcm4343.inc'
src=controller.read_text(encoding='utf-8-sig')
src=src[:src.index('static void bt_bam_write')].replace('#if defined(_WIN32) || defined(__linux__)','#if 0').replace('#ifdef _WIN32','#if 0')
stubs=r'''
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MSM_RAM_SIZE 65536
#define ISR_TXLEV 1
#define UARTDM_IMR 0xb0
#define UARTDM_RXSNAP 0xbc
typedef int MemoryRegion, qemu_irq;
typedef struct {unsigned sw_ofsts, evnt_reg, desc_fifo_addr, fifo_sizes, irq_stts;} MsmBamPipe;
typedef struct { MsmBamPipe pipes[8]; } MsmBamState;
static uint8_t g_ddr_ptr[MSM_RAM_SIZE];
static void bam_update_irq(MsmBamState *s,bool b){}
static void qemu_set_irq(int s,int b){}
static uint32_t g_random_int(void){return 123;}
static uint16_t lduw_le_p(const uint8_t *p){uint16_t v;memcpy(&v,p,2);return v;}
static uint32_t ldl_le_p(uint8_t *p){uint32_t v;memcpy(&v,p,4);return v;}
static void stw_le_p(uint8_t *p,uint16_t v){memcpy(p,&v,2);}
static void stl_le_p(uint8_t *p,uint32_t v){memcpy(p,&v,4);}
static void stq_le_p(uint8_t *p,uint64_t v){memcpy(p,&v,8);}
'''
test=r'''
static WatchBluetooth bt;
static void submit(unsigned pipe, uint32_t offset, uint16_t length){
    MsmBamPipe *p=&bt.bam.pipes[pipe];
    p->fifo_sizes=68;
    p->desc_fifo_addr=pipe*64;
    uint8_t *d=g_ddr_ptr+p->desc_fifo_addr+p->evnt_reg;
    stl_le_p(d,offset);
    stw_le_p(d+4,length);
    p->evnt_reg=(p->evnt_reg+8)%64;
    bt_dma(&bt,pipe);
    assert(p->sw_ofsts==p->evnt_reg);
}
#include <io.h>
#include <fcntl.h>
int main(void){
    _setmode(_fileno(stdin),_O_BINARY);
    uint8_t *tx=g_ddr_ptr+1024,*rx=g_ddr_ptr+2048;
    tx[0]=1;
    while(fread(tx+1,1,3,stdin)==3){
        int n=tx[3];
        assert(fread(tx+4,1,n,stdin)==n);
        submit(6,1024,2);
        submit(6,1026,n+2);
        submit(7,2048,512);
        assert(rx[0]==4 && rx[1]==14 && rx[4]==tx[1] && rx[5]==tx[2] && !rx[6]);
    }
    assert(bt.patches==177);
    memcpy(tx,(uint8_t[]){1,1,4,5,0x33,0x8b,0x9e,4,0},9);
    submit(6,1024,9);
    submit(7,2048,512);
    assert(rx[1]==15 && rx[8]==2 && rx[26]==1);
    memcpy(tx,(uint8_t[]){1,0x19,4,10,1,0,0,0,0x12,2,1,0,0,0},14);
    submit(6,1024,14);
    submit(7,2048,512);
    assert(rx[8]==7 && !memcmp(rx+17,"Offline Phone",13));
    memcpy(tx,(uint8_t[]){1,5,4,13,1,0,0,0,0x12,2,0,0,1,0,0,0,1},17);
    submit(6,1024,17);
    submit(7,2048,512);
    assert(bt.connected && rx[8]==3 && rx[10]==0);
    for(int accept=0;accept<2;accept++){
        bcm_command(&bt,0x0411,(uint8_t[]){1,0},2);
        assert(bt.auth==BT_WAIT_KEY);
        bcm_command(&bt,0x040c,offline_phone,6);
        assert(bt.auth==BT_WAIT_IO);
        bcm_command(&bt,0x042b,(uint8_t[]){1,0,0,0,0x12,2,1,0,5},9);
        assert(bt.auth==BT_WAIT_CONFIRM);
        bcm_command(&bt,accept?0x042c:0x042d,offline_phone,6);
        assert(bt.bonded==accept);
        assert(bt.auth==(accept?BT_AUTHENTICATED:BT_IDLE));
        submit(7,2048,512);
    }
    uint8_t remembered[22];
    memcpy(remembered,offline_phone,6);
    memcpy(remembered+6,bt.key,16);
    bcm_command(&bt,0x0411,(uint8_t[]){1,0},2);
    bcm_command(&bt,0x040b,remembered,22);
    assert(bt.auth==BT_AUTHENTICATED);
    submit(7,2048,512);
    memcpy(tx,(uint8_t[]){2,1,0x20,10,0,6,0,1,0,8,9,2,0,0xab,0xcd},15);
    submit(6,1024,15);
    submit(7,2048,512);
    assert(rx[1]==0x13 && rx[8]==2 && rx[17]==9 && rx[21]==0xab && rx[22]==0xcd);
    /* SDP L2CAP connect, configure, service search and disconnect. */
    bt_acl(&bt,(uint8_t[]){8,0,1,0,2,2,4,0,1,0,0x41,0},12);
    submit(7,2048,512);
    assert(bt.sdp_channel==0x41 && rx[17]==3 && rx[21]==0x40 && rx[38]==4);
    bt_acl(&bt,(uint8_t[]){8,0,1,0,4,3,4,0,0x40,0,0,0},12);
    submit(7,2048,512);
    assert(rx[17]==5 && rx[21]==0x41);
    bt_acl(&bt,(uint8_t[]){13,0,0x40,0,2,0,7,0,8,0x35,3,0x19,0x11,1,0,8,0},17);
    submit(7,2048,512);
    assert(rx[15]==0x41 && rx[17]==3 && rx[19]==7 && rx[22]==0);
    bt_acl(&bt,(uint8_t[]){8,0,1,0,6,4,4,0,0x40,0,0x41,0},12);
    submit(7,2048,512);
    assert(!bt.sdp_channel && rx[17]==7);
    memcpy(tx,(uint8_t[]){1,6,4,3,1,0,0x13},7);
    submit(6,1024,7);
    submit(7,2048,512);
    assert(!bt.connected && rx[8]==5);
    puts("HCD stream, DMA, inquiry, name, connect, pairing, rejection, reconnect, L2CAP echo and disconnect passed");
}
'''
Path('bt_replay.c').write_text(stubs+src+test)
subprocess.run(['gcc','-O2','-Wall','bt_replay.c','-o','bt_replay.exe'],check=True)
hcd=lookup('/etc/bluetooth/BCM4343A0_001.001.034.0047.0135_ORC_W2.hcd')
subprocess.run([str(Path('bt_replay.exe').resolve())],input=hcd,check=True)



