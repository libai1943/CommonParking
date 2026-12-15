function report=CheckNeuralTopology(folder,exact)
% Verify published cache counts or recompute and compare every field.
root=SetupCommonParking();
if nargin<1,folder=getenv('COMMONPARKING_NEURAL_CACHE');end
if isempty(folder),folder=fullfile(root,'data','neural_field_1cm');end
if nargin<2,exact=false;end
expected=jsondecode(fileread(fullfile(root,'protocol','neural_topology.json')));
report=struct2table(expected);
for k=1:12
 e=expected(k);
 assert(e.scene==k);
 file=fullfile(folder,sprintf('Case%d.mat',k));
 assert(isfile(file),'Missing %s. Run PrepareNeuralTopology first.',file);
 stored=load(file,'data');x=stored.data;
 p=cp.PlanningCase(LoadCase(k));
 assert(x.count==e.count&&x.target==e.target&&nnz(x.blocked)==e.blocked&& ...
    nnz(x.weights)==e.nonzeros&&x.valid==e.valid&&isequaln(x.vehicle,p.vehicle), ...
    'Cache summary mismatch in %s.',file);
 if exact
  rebuilt=neuralfield.NeuralFieldTopology(p);
  assert(isequaln(x,rebuilt),'Topology differs from recomputation for case %d.',k);
 end
end
fprintf('Verified %d neural field caches. Full recomputation = %d.\n',height(report),exact);
end

