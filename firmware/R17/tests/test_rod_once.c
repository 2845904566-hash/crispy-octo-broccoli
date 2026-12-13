#include "rod_once.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
 Params p;params_defaults(&p);
 unsigned initial[2]={0},push[2]={0},back[2]={0},transitions[RT_DONE+1]={0};
 RodPhase previous=RT_DONE;
 for(uint32_t ms=0;ms<rod_total_ms(&p)+1000u;ms+=10u) {
  RodCommand c=rod_command(ms,&p);
  assert(!c.out.enabled);
  for(unsigned w=0;w<4;w++)assert(c.out.duty[w]==0);
  if(c.phase!=previous){transitions[c.phase]++;previous=c.phase;}
  if(c.phase==RT_INITIAL) {
   initial[0]+=c.out.tt_left!=0;initial[1]+=c.out.tt_right!=0;
   assert(c.out.tt_left==0 || c.out.tt_left==-LEFT_PUSH_POLARITY);
   assert(c.out.tt_right==0 || c.out.tt_right==-RIGHT_PUSH_POLARITY);
  } else assert(!(c.out.tt_left && c.out.tt_right));
  if(c.phase==RT_LEFT_PUSH) {assert(c.out.tt_left==LEFT_PUSH_POLARITY && c.out.open_gates==LEFT_GATE);push[0]++;}
  if(c.phase==RT_RIGHT_PUSH) {assert(c.out.tt_right==RIGHT_PUSH_POLARITY && c.out.open_gates==RIGHT_GATE);push[1]++;}
  if(c.phase==RT_LEFT_OUT) {assert(c.out.tt_left==-LEFT_PUSH_POLARITY && !c.out.open_gates);back[0]++;}
  if(c.phase==RT_RIGHT_OUT) {assert(c.out.tt_right==-RIGHT_PUSH_POLARITY && !c.out.open_gates);back[1]++;}
  if(c.phase==RT_WAIT || c.phase==RT_INITIAL_HOLD || c.phase==RT_BETWEEN || c.phase==RT_LEFT_CLOSE ||
     c.phase==RT_LEFT_REVERSE || c.phase==RT_RIGHT_CLOSE || c.phase==RT_RIGHT_REVERSE || c.phase==RT_DONE)
   assert(!c.out.tt_left && !c.out.tt_right && !c.out.open_gates);
  if(ms>=rod_total_ms(&p))assert(c.finished && c.phase==RT_DONE);
 }
 for(unsigned i=0;i<2;i++) {
  assert(initial[i]*10u==p.tt_initial_ms[i]);assert(push[i]*10u==p.tt_push_ms[i]);assert(back[i]*10u==p.tt_extend_ms[i]);
 }
 for(unsigned i=0;i<=RT_DONE;i++)assert(transitions[i]==1);
 assert(rod_command(UINT32_MAX,&p).finished);
 assert(LEFT_OPEN_US==1560 && RIGHT_OPEN_US==1440);
 printf("ROD ONCE PASS: one initial expansion, one independent left and right collection cycle; chassis always zero; finite %lums; no repeat after done\n",(unsigned long)rod_total_ms(&p));
 return 0;
}
