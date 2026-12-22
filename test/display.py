"""Run from the MCU root. Exercise the actual strip renderer with a mock LCD."""
from pathlib import Path
import tempfile,subprocess
lib=Path("src/lib_7789/lib_7789.c").read_text()
renderer=lib[lib.index("void lcd_draw_spectrum("):]
mock=r'''
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <stdlib.h>
static uint16_t lcd_buffer[4096],fb[68][320];
static unsigned transfers,regno,window[4];
static bool dma_busy;
static unsigned x_crtd(unsigned x){return x;}
static unsigned y_crtd(unsigned y){return y;}
static void lcd_send_cmd_8(unsigned cmd){
 if(cmd==42)regno=0;
 else if(cmd==43)assert(regno==2);
 else assert(cmd==44 && regno==4);
}
static void lcd_send_data_16(unsigned v){assert(regno<4);window[regno++]=v;}
static void lcd_dma_send(unsigned pixels){
 unsigned x=window[0],y=window[2];
 assert(x%8==0 && window[1]==x+7 && window[1]<320);
 assert(pixels>=8 && pixels<=544 && pixels%8==0);
 assert(window[3]==y+pixels/8-1 && y+pixels/8<=68);
 for(unsigned i=0;i<pixels;i++)fb[y+i/8][x+i%8]=lcd_buffer[i];
 transfers++;
}
'''
test=r'''
int main(void){
 uint8_t h[320]={0};
 for(int i=0;i<68;i++)for(int x=0;x<320;x++)fb[i][x]=0x0025;
 for(int frame=0;frame<1000;frame++){
  if(frame==1)h[7]=67;
  if(frame==2)h[7]=0;
  if(frame>2)for(int j=0;j<frame%320;j++)h[rand()%320]=rand()%68;
  transfers=0;
  lcd_draw_spectrum(h);
  assert(transfers<=40);
  if(frame==1||frame==2)assert(transfers==2);
  for(unsigned x=0;x<320;x++){
   int a=x?h[x-1]:h[x],b=h[x],c=x<319?h[x+1]:h[x];
   for(int y=0;y<68;y++){
    bool lit=y==b||(y<b && (y>a || y>c));
    assert(fb[67-y][x]==(lit?0x055f:0x0025));
   }
  }
  transfers=0;
  lcd_draw_spectrum(h);
  assert(!transfers);
 }
 puts("1000 frames OK, including steep strip boundaries and repeat frames");
}
'''
with tempfile.TemporaryDirectory(dir=".") as d:
 exe=Path(d)/'test'
 subprocess.run(['cc','-x','c','-O2','-o',str(exe),'-'],input=mock+next(line for line in Path('src/lib_7789/lib_7789.h').read_text().splitlines() if 'LCD_SPECTRUM_HEIGHT =' in line)+'\n'+renderer+test,text=True,check=True)
 subprocess.run([str(exe)],check=True)
