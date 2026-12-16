function raw=InitialSearch(c,options)
root=getenv('COMMONPARKING_SHARED_SEEDS');base=BenchmarkConfig();
fraction=c.vehicle.kappa_max/base.vehicle.kappa_max;if fraction>.999,fraction=.8;end
file=fullfile(root,sprintf('f%03d',round(100*fraction)),sprintf('Case%d.mat',c.id));
if ~isempty(root)&&isfile(file)
 stored=load(file,'raw','vehicle','physical_vehicle','certificate','task','obstacle','generation_wall_s');
 names={'lw','lf','lr','lb','v_forward','v_reverse','a_accel','a_brake','wmax'};
 matched=isfield(stored,'task')&&isfield(stored,'obstacle')&&isequaln(stored.task,c.task)&&isequaln(stored.obstacle,c.obstacle)&&all(cellfun(@(n)isequaln(stored.physical_vehicle.(n),c.vehicle.(n)),names));
 if matched&&stored.vehicle.kappa_max<=c.vehicle.kappa_max+1e-12&&stored.raw.success&&stored.certificate.swept_body_safe
  assert(isfield(stored,'generation_wall_s'),'Shared search requires a measured generation time.');
  cp.SeedClock('charge',file,stored.generation_wall_s);
  raw=stored.raw;raw.shared_initialization=true;raw.seed_file=file;return;
 end
end
options=cp.ApplyBudget(options);raw=parking.SearchHybridAStar(c,options,hacg.Geometry(c));
end
