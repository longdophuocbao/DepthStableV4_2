function build_replay_model()
% A discrete variable-step source preserves nonuniform sample times and gaps.
mdl='AC18_FieldReplay44';
assert(~bdIsLoaded(mdl),'Close the previous replay model first.');
new_system(mdl);
workspace=get_param(mdl,'ModelWorkspace');
assignin(workspace,'fieldSamples44',[(0:.01:.01).' zeros(2,12)]);
cleanup=onCleanup(@()close_system(mdl,0));
set_param(mdl,'SolverType','Variable-step','Solver','VariableStepDiscrete','StopTime','fieldSamples44(end,1)','MaxStep','auto','ReturnWorkspaceOutputs','on');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[mdl '/MCU samples'], ...
    'FunctionName','field_source44','Parameters','fieldSamples44','Position',[35 148 190 192]);
add_block('simulink/Sinks/To Workspace',[mdl '/Verify replay'],'VariableName','logged44','SaveFormat','Timeseries','MaxDataPoints','inf','Position',[335 36 490 70]);
add_block('simulink/Signal Routing/Demux',[mdl '/Signals'],'Outputs','[2 3 1 4 2]','Position',[275 103 280 353]);
add_line(mdl,'MCU samples/1','Signals/1','autorouting','on');
add_line(mdl,'MCU samples/1','Verify replay/1','autorouting','on');
labels={'Depth target and estimate','Lift reference lift tail','Applied PWM','Mode run and limits','Sliding and Smith'};
for k=1:5
    y=110+(k-1)*55;
    add_block('simulink/Sinks/Scope',[mdl '/' labels{k}],'Position',[535 y 570 y+32]);
    add_line(mdl,['Signals/' num2str(k)],[labels{k} '/1'],'autorouting','on');
end
save_system(mdl,fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']));
end

