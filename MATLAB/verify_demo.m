function verify_demo()
% Local, repeatable smoke test. The synthetic signals are not field data.
p=fullfile(fileparts(mfilename('fullpath')),'..','Examples','DEMO_SYNTHETIC');
R=replay_trial(p,false,true);
assert(R.metadata.synthetic && height(R.data)==1200 && R.replayError==0);
A=check_controller(R.data);
assert(max(abs(A.depth_delta))<1e-3 && all(isfinite(A.duty)));
S=nominal_closed_loop(R.data);
assert(all(isfinite(S.sim_lift)) && all(abs(S.sim_duty)<=.95));
X=R.input;
X(:,1)=X(:,1)+0.00017*sin((0:1199)'*.3);
X(500:end,1)=X(500:end,1)+.04;
si=Simulink.SimulationInput('AC18_FieldReplay44');
si=si.setVariable('fieldSamples44',X,'Workspace','AC18_FieldReplay44');
si=si.setModelParameter('StopTime',sprintf('%.17g',X(end,1)));
out=sim(si);
[ok,id]=ismembertol(X(:,1),out.logged44.Time,1e-9,'DataScale',1);
assert(all(ok)&&isequal(out.logged44.Data(id,:),X(:,2:end)));
disp('PASS: 1200 x 12, jitter, gap, checkpoint calculation and nominal closed loop.');
end
