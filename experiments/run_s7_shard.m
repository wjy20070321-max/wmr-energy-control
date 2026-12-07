function T = run_s7_shard(shard_id, n_shards)
%RUN_S7_SHARD Recompute only the structural OOD S7 confirmation runs.
arguments
    shard_id (1,1) double {mustBeInteger,mustBePositive}
    n_shards (1,1) double {mustBeInteger,mustBePositive}
end
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, '02_models', 'battery_dc_bus')); addpath(fullfile(project_root, '02_models', 'spmsm_drive'));
addpath(fullfile(project_root, '02_models', 'differential_drive')); addpath(fullfile(project_root, '02_models', 'coupled_plant'));
addpath(fullfile(project_root, '03_controllers', 'foc')); addpath(fullfile(project_root, '03_controllers', 'outer')); addpath(fullfile(project_root, '04_experiments')); addpath(fullfile(project_root, '06_analysis'));
controllers = ["B0","B1","B2","B3","B4","P"];
items = cell(180,3); q=0;
for seed=23001:23030
    for c=1:numel(controllers), q=q+1; items(q,:)={controllers(c),"S7",seed}; end
end
idx = (1:q).'; idx = idx(mod(idx-1,n_shards)+1==shard_id);
p = default_outer_controller_params(default_coupled_plant_params());
out_dir = fullfile(project_root,'05_data','raw',sprintf('batch_confirmatory_v2_s7_shard_%02d',shard_id));
if ~isfolder(out_dir), mkdir(out_dir); end
res=cell(1,numel(idx));
if isempty(gcp('nocreate')), parpool('local',min(8,numel(idx))); end
parfor j=1:numel(idx)
    it=items(idx(j),:); res{j}=run_confirmatory_one(string(it{1}),string(it{2}),it{3},p);
end
mc=cell(1,numel(res));
for j=1:numel(res)
    r=res{j}; mc{j}=r.metrics; sim=r.sim; metrics=r.metrics; scenario=r.scenario; %#ok<NASGU>
    run_id=sprintf('%s_%s_%05d',r.controller_id,r.scenario_id,r.seed);
    save(fullfile(out_dir,[run_id '.mat']),'sim','metrics','scenario','p','-v7.3');
end
T=struct2table([mc{:}]); writetable(T,fullfile(out_dir,sprintf('metrics_s7_shard_%02d.csv',shard_id)));
end
