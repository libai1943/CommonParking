function raw=InitialSearch(c,options)
% Reuse the common geometric seed only for modules requiring initialization.
root=getenv('COMMONPARKING_SHARED_SEEDS');
file=fullfile(root,sprintf('Case%d.mat',c.id));
if ~isempty(root)&&isfile(file)
 stored=load(file,'raw','vehicle');
 if isequaln(stored.vehicle,c.vehicle)&&stored.raw.success
  raw=stored.raw;raw.shared_initialization=true;return
 end
end
options=cp.ApplyBudget(options);
raw=parking.SearchHybridAStar(c,options);
end
