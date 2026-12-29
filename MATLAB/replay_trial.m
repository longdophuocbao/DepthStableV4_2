function R = replay_trial(folder,showPlots,runModel)
% Read the original MCU timeline. Never opens a port or drives an actuator.
if nargin<1 || isempty(folder)
    folder=uigetdir(fullfile(fileparts(mfilename('fullpath')),'..'),'Chọn thư mục một lượt đo');
    if isequal(folder,0), R=[]; return; end
end
if nargin<2,showPlots=true;end
if nargin<3,runModel=true;end
path=fullfile(folder,'03_ESP32_GNSS_Merged.csv');
if ~isfile(path),path=fullfile(folder,'01_ESP32_Raw_100Hz.csv');end
opts=detectImportOptions(path,'VariableNamingRule','preserve');
textFields=intersect(opts.VariableNames,{'trial_id','pass_id','source','utc_hhmmss','gnss_utc_date'});
opts=setvartype(opts,textFields,'string');
opts=setvartype(opts,setdiff(opts.VariableNames,textFields),'double');
T=readtable(path,opts);
valid=isfinite(T.timestamp_us)&isfinite(T.sample_id)&isfinite(T.u_applied);
if any(~valid),warning('Removing %d incomplete rows',sum(~valid));T=T(valid,:);end
assert(height(T)>1 && all(diff(T.timestamp_us)>0),'Need two or more increasing MCU times.');
t=(T.timestamp_us-T.timestamp_us(1))*1e-6;
R=struct('folder',folder,'data',T,'seconds',t,'missing',sum(max(0,diff(T.sample_id)-1)));
for item={'02_GNSS_Native','04_Experiment_Events','05_Ground_Truth'}
    file=fullfile(folder,[item{1} '.csv']);
    if isfile(file),R.(item{1}(4:end))=readtable(file,'TextType','string');end
end
R.metadata=jsondecode(fileread(fullfile(folder,'Configuration','experiment_metadata.json')));
R.initial=jsondecode(fileread(fullfile(folder,'Configuration','initial_states.json')));
R.signals={'depth_target','est_depth','sp_ref','lift_filt','tail_filt','u_applied','mode','run_state','limit_fwd','limit_rev','s','y_pred'};
R.input=[t T{:,R.signals}];
assert(all(isfinite(R.input),'all'),'Invalid input values');
R.depthRecomputed=depthModel(T.lift_filt,T.tail_filt,T.height_soil_mm);
R.modelErrorMax=max(abs(R.depthRecomputed-T.est_depth));
if runModel
    thisDir=fileparts(mfilename('fullpath'));
    if isempty(which('field_source44')),addpath(thisDir);end
    mdl='AC18_FieldReplay44';
    file=fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']);
    if ~isfile(file),build_replay_model;end
    load_system(file);
    simIn=Simulink.SimulationInput(mdl);
    simIn=simIn.setVariable('fieldSamples44',R.input,'Workspace',mdl);
    simIn=simIn.setModelParameter('StopTime',sprintf('%.17g',t(end)));
    simOut=sim(simIn);
    R.simulated=simOut.logged44;
    [present,idx]=ismembertol(t,R.simulated.Time,1e-9,'DataScale',1);
    assert(all(present),'Simulink missed one or more MCU timestamps.');
    y=reshape(R.simulated.Data,numel(R.simulated.Time),[]);
    R.replayError=max(abs(y(idx,:)-R.input(:,2:end)),[],'all');
    if showPlots
        assignin(get_param(mdl,'ModelWorkspace'),'fieldSamples44',R.input);
        open_system(mdl);
    end
end
if showPlots
    f=figure('Name','DepthStable V4.4 | Replay','Color','w');
    tiledlayout(f,3,2,'TileSpacing','compact');
    nexttile;plot(t,[T.depth_target T.est_depth]);ylabel('Depth (mm)');legend('Target','Estimate');grid on
    nexttile;plot(t,[T.sp_ref T.lift_filt T.y_pred]);ylabel('Lift (deg)');legend('Reference','Filtered','Smith');grid on
    nexttile;stairs(t,[T.u_hardware T.u_applied]);ylabel('PWM duty');legend('Requested','Applied');grid on
    nexttile;stairs(t,[T.limit_fwd T.limit_rev T.run_state]);legend('Top','Reverse','Run');grid on
    nexttile;plot(t,[T.tail_raw T.tail_filt]);ylabel('Tail (deg)');xlabel('MCU time (s)');grid on
    nexttile;
    if ismember('lat_deg',T.Properties.VariableNames)&&any(isfinite(T.lat_deg))
        i=find(isfinite(T.lat_deg),1);
        plot((T.lon_deg-T.lon_deg(i))*111320*cosd(T.lat_deg(i)),(T.lat_deg-T.lat_deg(i))*111320);
        axis equal;grid on;xlabel('East (approx. m)');ylabel('North (approx. m)');
    else
        plot(t,T.s);ylabel('Sliding surface');xlabel('MCU time (s)');grid on
    end
    sgtitle(string(R.metadata.trial_id),'Interpreter','none')
end
fprintf('Replay: %d samples | %.3f s | %d missing IDs | max depth recomputation delta %.6g mm\n',height(T),t(end),R.missing,R.modelErrorMax);
end

function d=depthModel(a,b,h)
d=53.76519901-.42598060*a+1.48380231*b-.40170446*h+.04849764*a.^2-.00073745*a.*b-.00101260*b.^2+.00044869*b.*h-.00080609*h.^2-15;
end

