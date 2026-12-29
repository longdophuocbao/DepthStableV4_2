function S=nominal_closed_loop(T,gains)
% Offline only. Recorded tail and soil are exogenous inputs. The plant is
% -K/(s*(tau*s+1)) with a sampled input delay, NOT an identified soil model.
% Simulate contiguous Auto/Manual runs. Gaps and limit contacts split runs.
if nargin<2,gains=struct;end
names={'Kp','Ki','Kd','K1','K2'};
for k=1:numel(names)
    key=names{k};
    if isfield(gains,key)
        validateattributes(gains.(key),{'numeric'},{'scalar','finite','real'});
        T.(key)(:)=gains.(key);
    end
end
n=height(T);dt=.01;clip=@(v,b)max(-b,min(b,v));
use=T.run_state==1 & T.mode<2 & ~T.limit_fwd & ~T.limit_rev & T.sensor_status==0;
restart=[true;diff(T.sample_id)~=1 | diff(T.mode)~=0 | diff(T.L)~=0 | diff(T.K)~=0 | diff(T.tau1)~=0 | ~use(1:end-1)] | T.controller_reset~=0;
A=nan(n,1);D=A;U=A;Y=A;segment=zeros(n,1);run=0;
hist=T{:,cellstr(compose('delay_%d',0:63))};
for i=1:n
    if ~use(i),continue;end
    K=T.K(i);tau=max(1e-4,T.tau1(i));L=T.L(i);
    if restart(i)
        run=run+1;
        a=T.lift_filt(i);v=T.pre_v_wd(i);
        nd=T.pre_y_nd(i);wd=T.pre_y_wd(i);vn=T.pre_v_nd(i);vd=T.pre_v_wd(i);
        last=T.pre_pred(i);u=T.u_prev(i);swint=T.pre_sw_int(i);ei=T.pre_e_int(i);
        x=T.ref_x1(i);vx=T.ref_x2(i);
        if T.controller_reset(i),x=a;vx=0;ei=0;swint=0;last=a;end
        idx=1+T.history_index(i);delay=T.delay_steps(i);buf=hist(i,:);
        if T.model_reset(i)
            nd=0;wd=0;vn=0;vd=0;idx=1;delay=min(64,max(double(L>0),round(L/dt)));buf(:)=0;
        end
        x1=T.pre_dot_x1(i);x2=T.pre_dot_x2(i);y1=T.pre_dot_y1(i);y2=T.pre_dot_y2(i);
    end
    segment(i)=run; A(i)=a;
    b=T.tail_filt(i);h=T.height_soil_mm(i);
    D(i)=53.76519901-.42598060*a+1.48380231*b-.40170446*h+.04849764*a*a-.00073745*a*b-.00101260*b*b+.00044869*b*h-.00080609*h*h-15;
    if T.mode(i)==1
        r=T.alpha_manual(i);
    elseif b<20
        r=15;
    else
        slope=max(.1,-.42598060+2*.04849764*a-.00073745*b);
        r=max(5,min(35,a+clip(.5*(T.depth_target(i)-D(i))/slope,5)));
    end
    w=T.omega_ref(i);
    acc=clip(w*w*(r-x)-2*T.ref_zeta(i)*w*vx,T.ref_amax(i));
    v0=vx;vx=clip(vx+acc*dt,T.ref_vmax(i));dd=(vx-v0)/dt;x=x+vx*dt;
    delayed=u;
    if delay>0
        delayed=buf(idx);buf(idx)=u;idx=1+mod(idx,delay);
    end
    decay=exp(-dt/tau);
    vn=decay*vn-(1-decay)*K*u;vd=decay*vd-(1-decay)*K*delayed;
    nd=nd+vn*dt;wd=wd+vd*dt;pred=a+nd-wd;Y(i)=pred;
    dx=(pred-last)/dt;last=pred;
    w0=2*pi*T.fc_de(i)*dt;al=sin(w0)/1.4142;c=cos(w0);
    deriv=((1-c)*(.5*dx+x1+.5*x2)+2*c*y1-(1-al)*y2)/(1+al);
    x2=x1;x1=dx;y2=y1;y1=deriv;
    e=clip(x-pred,40);de=vx-deriv;ei=clip(ei+e*dt,1);
    kp=T.Kp(i);ki=T.Ki(i);kd=T.Kd(i);
    s=kp*e+ki*ei+kd*de;
    F=kp*de+ki*e+kd*(dd+deriv/tau);G=kd*K/tau;
    swint=clip(swint-T.K2(i)*sign(s)*dt,3);
    if abs(G)>1e-6
        eq=clip(-F/G,1);sw=clip((-T.K1(i)*sqrt(abs(s))*sign(s)+swint)/G,1);
        u=clip(eq+sw,.95);
    else
        u=0;
    end
    U(i)=u;
    if delay>0,plantInput=buf(idx);else,plantInput=u;end
    v=decay*v-(1-decay)*K*plantInput;
    a=a+v*dt;
end
S=table(T.sample_id,segment,A,D,Y,U,'VariableNames',{'sample_id','segment','sim_lift','sim_depth','sim_pred','sim_duty'});
end
