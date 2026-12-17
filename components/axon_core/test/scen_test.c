/* scenario tests: mute, re-pluck, hammer-on, bend, noise only, crosstalk */
#include "axon_core.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define FSL 8000.f
static uint32_t rng=777; static float fr(void){rng=rng*1664525u+1013904223u;return ((rng>>8)&0xffff)/32768.f-1.f;}
static double T;
static void cb(void*c,int s,axon_evt_t t,int v,int vel){(void)c;
  const char*n[]={"NOTE_OFF","NOTE_ON ","BEND    "};
  if(t==AXON_BEND) printf("  %7.1f ms  str%d BEND %5d (%+.2f st)\n",T*1000,s,v,(v-8192)/8192.0*2);
  else printf("  %7.1f ms  str%d %s note %d vel %d\n",T*1000,s,n[t],v,vel);}
/* generator: list of segments; each segment has f0->f1 glide, amplitude env */
typedef struct{double t0,t1,f0,f1,amp,tau;int pluck;int grp;}Seg;
static float gen(int st,double fs,const Seg*sg,int ns,double t,double*ph){
  float x=0; for(int k=0;k<ns;k++){ if(t<sg[k].t0||t>=sg[k].t1)continue;
    double u=t-sg[k].t0; double f=sg[k].f0+(sg[k].f1-sg[k].f0)*(u/(sg[k].t1-sg[k].t0));
    ph[sg[k].grp]+=6.2831853*f/fs; float e=sg[k].amp*expf(-(float)u/sg[k].tau);
    if(sg[k].pluck) e*=1.f-expf(-(float)u/0.0015f);
    float y=0; for(int h=1;h<=10;h++){ if(f*h>0.42*fs)break; float a=1.f/powf(h,1.1f); if(st<3&&h==2)a*=1.5f; if(st<3&&h==1)a*=0.6f; y+=a*sinf(h*(float)ph[sg[k].grp]+0.7f*h);} 
    x+=e*y*0.45f; if(sg[k].pluck&&u<0.004) x+=0.17f*fr()*e*(1-u/0.004f);} return x; }
static void run(const char*title,int st,const Seg*sg,int ns,double dur,float noise,float xtalk_amp,double xt_f){
  printf("\n== %s ==\n",title);
  axon_t A; axon_init(&A,FSL,cb,NULL); double fs=FSL*(st>=4?2:1); double ph[8]={0}, ph2[8]={0}; 
  Seg xs={0.0,dur,xt_f,xt_f,xtalk_amp,1e9,0,0};
  int N=(int)(dur*fs);
  for(int i=0;i<N;i++){ double t=i/fs; T=t; float x=gen(st,fs,sg,ns,t,ph); if(xtalk_amp>0) x+=gen(st,fs,&xs,1,t,ph2);
    x+=noise*fr()+0.03f; x=floorf(x*2048+.5f)/2048; axon_push(&A,st,x);} }
int main(void){
  { Seg s[]={{0.05,0.6,110,110,0.5,1.5,1,0}}; run("A: pluck A2 then end of signal (should NOTE_ON 45, NOTE_OFF only when env collapses)",1,s,1,1.2,0.004f,0,0);} 
  { Seg s[]={{0.05,0.40,110,110,0.5,1.5,1,0},{0.40,0.41,110,110,0.0,1,0,1}}; 
    /* muting: signal stops abruptly at 0.4 s */ run("B: muted at 400 ms (NOTE_OFF within ~15 ms)",1,s,1,0.7,0.004f,0,0);} 
  { Seg s[]={{0.05,0.9,196,196,0.5,0.6,1,0},{0.40,0.9,196,196,0.5,0.6,1,1}}; 
    run("C: G3 re-plucked at 400 ms while still sounding (expect OFF+ON near 400 ms)",3,s,2,1.0,0.004f,0,0);} 
  { Seg s[]={{0.05,0.35,196,196,0.5,1.5,1,0},{0.35,0.9,246.94,246.94,0.45,1.5,0,1}}; 
    run("D: hammer-on G3(55) -> B3(59) at 350 ms, no new pluck",3,s,2,1.0,0.004f,0,0);} 
  { Seg s[]={{0.05,0.4,329.63,329.63,0.5,1e9,1,0},{0.4,0.8,329.63,370.0,0.5,1e9,0,0},{0.8,1.1,370.0,370.0,0.5,1e9,0,0}}; 
    run("E: e-string bend: E4 held, then glide to ~F#4 (+1.9 semitone) 400-800 ms",5,s,3,1.2,0.004f,0,0);} 
  { Seg s[]={{9,10,100,100,0,1,0,0}}; run("F: noise only, no signal (expect NO events)",0,s,1,1.0,0.01f,0,0);} 
  { Seg s[]={{0.05,0.9,110,110,0.5,1.5,1,0}}; run("G: A2 pluck with -20 dB crosstalk of D3 (146.8 Hz) -> still 45",1,s,1,0.8,0.004f,0.05f,146.83);} 
  { Seg s[]={{0.05,0.9,110,110,0.05,1.5,1,0}}; run("H: very soft pluck A2 (-26 dB) with 50 Hz hum",1,s,1,0.8,0.004f,0,0);} 
  return 0; }
