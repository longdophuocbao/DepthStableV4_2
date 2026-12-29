function A=check_controller(T)
% One-step replay from each recorded checkpoint, even after missing sample IDs.
% Input is the ESP or merged table. No plant, no hardware. Float32 like ESP.
dt=single(.01);
clip=@(x,lo,hi)max(single(lo),min(single(hi),x));
a=single(T.lift_filt); b=single(T.tail_filt); h=single(T.height_soil_mm);
A=table(T.sample_id,'VariableNames',{'sample_id'});
A.lift=lowpass(single(T.lift_raw),T.fc_lift,T,'lift');
A.tail=lowpass(single(T.tail_raw),T.fc_tail,T,'tail');
D=single(53.76519901)-single(.42598060).*a+single(1.48380231).*b-single(.40170446).*h;
D=D+single(.04849764).*a.*a-single(.00073745).*a.*b-single(.00101260).*b.*b;
D=D+single(.00044869).*b.*h-single(.00080609).*h.*h-single(15);
A.depth=D;
slope=max(single(.1),single(-.42598060)+single(2*.04849764).*a-single(.00073745).*b);
ref=clip(a+clip(single(.5).*((single(T.depth_target)-D)./slope),-5,5),5,35);
ref(b<20)=15;
ref(T.mode==1)=single(T.alpha_manual(T.mode==1));
ref(T.mode>=2)=a(T.mode>=2);
ref=clip(ref,0,40);
A.raw=ref;
reset=T.controller_reset==1;
x=single(T.ref_x1);v=single(T.ref_x2);
x(reset)=a(reset);v(reset)=0;
w=single(T.omega_ref);am=single(T.ref_amax);vm=single(T.ref_vmax);
acc=clip(w.*w.*(ref-x)-2.*single(T.ref_zeta).*w.*v,-am,am);
vel=clip(v+acc.*dt,-vm,vm);dd=(vel-v)./dt;x=x+vel.*dt;
% Delayed model input is the element overwritten in this cycle.
u=single(T.u_prev);lag=u;
for j=0:63
    idx=T.history_index==j & T.delay_steps>0;
    if any(idx),buf=T.(sprintf('delay_%d',j));lag(idx)=single(buf(idx));end
end
K=single(T.K);tau=single(T.tau1);
z=T.model_reset==1;
lag(z & T.L>=dt/2)=0;
alpha=exp(-dt./tau);alpha(tau<=0)=0;
yn=single(T.pre_y_nd);yd=single(T.pre_y_wd);vn=single(T.pre_v_nd);vd=single(T.pre_v_wd);
yn(z)=0;yd(z)=0;vn(z)=0;vd(z)=0;
yn=yn+(alpha.*vn+(1-alpha).*(-K).*u).*dt;
yd=yd+(alpha.*vd+(1-alpha).*(-K).*lag).*dt;
pred=a+(yn-yd);
old=single(T.pre_pred);old(reset)=a(reset);
dotActual=lowpass((pred-old)./dt,T.fc_de,T,'dot');
e=clip(x-pred,-40,40);de=vel-dotActual;
ei=single(T.pre_e_int);ei(reset)=0;ei=clip(ei+e.*dt,-1,1);
kp=single(T.Kp);ki=single(T.Ki);kd=single(T.Kd);
s=kp.*e+ki.*ei+kd.*de;
tau(abs(tau)<1e-4)=single(1e-4);
F=kp.*de+ki.*e+kd.*(dd+(1./tau).*dotActual);G=kd.*K./tau;
q=single(T.pre_sw_int);q(reset)=0;q=clip(q-single(T.K2).*sign(s).*dt,-3,3);
eq=clip(-F./G,-1,1);sw=clip((1./G).*(-single(T.K1).*sqrt(abs(s)).*sign(s)+q),-1,1);
eq(abs(G)<=1e-6)=0;sw(abs(G)<=1e-6)=0;
out=clip(eq+sw,-1,1);direct=T.mode==3;out(direct)=single(T.u_direct(direct))./255;
off=T.run_state==0 | T.mode==2;
out(off)=0;out(T.mode==2 & ~T.limit_fwd)=single(.35);
out=clip(out,-.95,.95);
out((out>0 & T.limit_fwd~=0)|(out<0 & T.limit_rev~=0))=0;
pred(off)=a(off);x(off)=ref(off);x(T.mode==2)=0;s(off)=0;
A.prediction=pred;A.reference=x;A.sliding=s;A.duty=out;
A.depth_delta=double(D)-T.est_depth;A.duty_delta=double(out)-T.u_applied;
end

function y=lowpass(x,fc,T,tag)
w=single(2*pi).*single(fc)./single(100);
c=cos(w);al=sin(w)./single(1.4142);den=1+al;
b0=((1-c)./2)./den;b1=(1-c)./den;
a1=-2.*c./den;a2=(1-al)./den;
get=@(s) single(T.(['pre_' tag '_' s]));
y=b0.*x+b1.*get('x1')+b0.*get('x2')-a1.*get('y1')-a2.*get('y2');
end
