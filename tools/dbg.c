#include "axon_core.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
static void cb(void*c,int s,axon_evt_t t,int v,int vel){(void)c;printf("   EVT str%d type%d val%d vel%d\n",s,t,v,vel);}
static uint32_t rng=1; static float fr(void){rng=rng*1664525u+1013904223u;return ((rng>>8)&0xffff)/32768.f-1.f;}
int main(int argc,char**argv){
  int st=atoi(argv[1]); float f=atof(argv[2]);
  axon_t A; axon_init(&A,8000.f,cb,NULL); float fs=8000.f*(st>=4?2:1);
  int N=(int)(0.12*fs);
  for(int i=0;i<N;i++){ double t=i/fs-0.02; float x=0;
    if(t>=0){ for(int k=1;k<=10;k++){ float a=1.f/powf(k,1.1f); if(st<3&&k==2)a*=1.5f; if(st<3&&k==1)a*=0.6f; x+=a*expf(-(float)t/(1.8f/sqrtf(k)))*sinf(6.2831853*f*k*t+0.7*k);} x*=0.5f*0.45f*(1-expf(-t/0.0015)); }
    x+=0.004f*fr()+0.01f*sinf(6.2831853*50*i/fs)+0.03f; x=floorf(x*2048+0.5f)/2048;
    axon_push(&A,st,x);
    if(i%1==0 && i>(int)(0.02*fs) && i<(int)(0.02*fs)+60) printf("%d x=%.3f env=%.3f d=%.3f\n",i,x,A.s[st].env,A.s[st].d1);
  }
}
