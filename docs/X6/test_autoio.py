# Run with python3 docs/X6/test_autoio.py after building droneer.
from pathlib import Path
import base64, json, subprocess, tempfile, zlib

root = Path(__file__).resolve().parents[2]
d = root/'target/droneer/x6'
fw = json.loads((d/'build/fmt_droneer-x6.px4').read_text())
app = (root/'target/pixhawk/fmt-io/project/build/fmt_io_droneer_x6.bin').read_bytes()
assert zlib.decompress(base64.b64decode(fw['image'])).count(app) == 1
src = (d/'board/io_auto.c').read_text()
# Exercise the actual register, BL, packet and migration logic with a fake serial peer.
mock = r'''
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include "io_image.h"
static uint32_t rev, board_id, capacity, actual, written;
static bool ap;
static int mode, erase, reboot, booted, baud;
static unsigned pos;
static uint8_t request[80];
#define IO_CODE_REBOOT 1
#define IO_REBOOT_MAGIC 0x315c
#define systime_msleep(x) ((void)0)
static bool speed(int x){baud=x;return true;}
static bool fmt_crc(void){
    if(booted || mode==1 || mode==10){
        actual=IO_CRC ^ (mode==10 && !booted);
        return true;
    }
    return false;
}
static bool fmt_request(int c,void *data,int len){reboot++;return c==1 && len==2;}
static bool send_bytes(const uint8_t *p, unsigned n){
    assert(n<=sizeof(request));
    memcpy(request,p,n);
    if(baud==115200){
        assert(p[n-1]==0x20);
        if(p[0]==0x23) erase++;
        if(p[0]==0x27){
            assert(erase==1 && p[1]+3==n && !(p[1]%4));
            assert(pos+p[1]<=sizeof(image) && !memcmp(image+pos,p+2,p[1]));
            pos+=p[1];
        }
        if(p[0]==0x30){assert(pos==sizeof(image) || mode==13);booted++;}
    }
    return true;
}
static bool receive(uint8_t *b,unsigned n,unsigned ms);
''' + src[src.index('static uint8_t crc8'):src.index('static bool fmt_request')] + r'''
static bool receive(uint8_t *b,unsigned n,unsigned ms){
    memset(b,0,n);
    if(baud==1500000){
        if(mode==2) return false;
        b[2]=request[2]; b[3]=request[3];
        if(n==6){
            b[0]=1;
            b[4]=b[2]==1 ? mode==3 : (mode==14?(b[3]==0?4:10):(b[3]==0?5:2));
        }else{
            assert(b[2]==50 && b[3]==10 && request[4]+256*request[5]==14662);
            if(mode==14) b[2]=b[3]=0;
            reboot++;
        }
        b[1]=crc8(b,n) ^ (mode==11);
        return true;
    }
    assert(baud==115200);
    if((mode<12 && !reboot) || (mode==14 && !reboot) || mode==4 || (mode==8 && request[0]==0x27))return false;
    uint32_t info[]={0,mode==5?2:5,mode==6?9:10,0,mode==7?65536:61440};
    if(n==6){
        uint32_t v=request[0]==0x29?(IO_CRC ^ (mode==9 || (!erase && mode!=13))):info[request[1]];
        memcpy(b,&v,4);
    }
    b[n-2]=0x12;b[n-1]=0x10;return true;
}
''' + src[src.index('static bool bl('):src.index('void x6_io_startup')] + r'''
int main(void){
    for(mode=0;mode<15;mode++){
        erase=reboot=booted=pos=written=0;
        const char *result=migrate();
        puts(result);
        assert(erase==(mode==0 || mode==8 || mode==9 || mode==10 || mode==12 || mode==14));
        assert(booted==(mode==0 || mode==10 || mode>=12));
        if(mode==1 || mode==2 || mode==3 || mode==11)assert(!reboot);
        if(mode==13)assert(!strcmp(result,"already current"));else if(booted)assert(!strcmp(result,"updated and verified"));
    }
}
'''
with tempfile.TemporaryDirectory() as tmp:
    exe=Path(tmp)/'check'
    subprocess.run(['cc','-I',str(d/'build'),'-x','c','-','-o',str(exe)],input=mock,text=True,check=True)
    subprocess.run([exe],check=True)
print('Embedded IO image and 15 simulated scenarios passed.')
