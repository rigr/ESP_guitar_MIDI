#include "axon_core.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
static void cb(void*c,int s,axon_evt_t t,int v,int vel){(void)c;(void)s;printf("   EVT type%d val%d vel%d\n",t,v,vel);}
static uint32_t rng=12345; static float fr(void){rng=rng*1664525u+1013904223u;return ((rng>>8)&0xffff)/32768.f-1.f;}
int main(int argc,char**argv){
  int st=atoi(argv[1]); float f=atof(argv[2]);
  axon_t A; axon_init(&A,8000.f,cb,NULL); float fs=8000.f*(st>=4?2:1);
  int N=(int)(0.12*fs); uint32_t last=0;
  for(int i=0;i<N;i++){ double t=i/fs-0.02; float x=0;
    if(t>=0){ for(int k=1;k<=10;k++){ if(f*k>0.42f*fs)break; float a=1.f/powf(k,1.1f); if(st<3&&k==2)a*=1.5f; if(st<3&&k==1)a*=0.6f; x+=a*expf(-(float)t/(1.8f/sqrtf(k)))*sinf(6.2831853*f*k*t+0.7*k);} x*=0.5f*0.45f*(1-expf(-t/0.0015));
      if(t<0.004) x+=0.5f*0.35f*fr()*(1-t/0.004); }
    x+=0.004f*fr()+0.01f*sinf(6.2831853*50*i/fs)+0.03f; x=floorf(x*2048+0.5f)/2048;
    axon_push(&A,st,x);
    if(A.s[st].pitch_n!=last){last=A.s[st].pitch_n; printf("t=%6.1fms pitch=%.1f cents-err=%+.0f env=%.3f fc=%.0f\n",(i/fs-0.02)*1000,A.s[st].pitch/256.0,(A.s[st].pitch/256.0-(69+12*log2(f/440)))*100,A.s[st].env,A.s[st].fc_cur);}
  }
}
