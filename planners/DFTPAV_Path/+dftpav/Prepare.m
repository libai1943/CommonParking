function [z,problem]=Prepare(path,c,o)
cp.Budget('check');
seed=cp.EmptyResult('DFTPAV_seed',c.id,'path');seed.path=path;ref=cpe.MakeReference(seed,c);
times=cp.GearTimes(ref,path);
micro=find(diff(path.s(path.cusp_indices))<1e-3);
micro=micro(micro>1&micro<numel(path.cusp_indices)-1);
if ~isempty(micro)
    removed=unique([micro(:);micro(:)+1]);
    path.cusp_indices(removed)=[];
    times(removed)=[];
end
n=numel(times)-1;z=[];segments=cell(n,1);
distances=diff(path.s(path.cusp_indices));
T=min(diff(times(:)),distances(:)/(1.1*o.gearSpeed));
fraction=linspace(0,1,o.constraintNodes)';
sampleMileage=interp1([0;cumsum(T)],path.s(path.cusp_indices),fraction*sum(T));
sampleMileage([1 end])=[0;path.s(end)];
seedPoses=cp.ArcPose(path.geometry.start,path.geometry.primitives,sampleMileage);
corridors=cell(o.constraintNodes,1);normalX=zeros(o.constraintNodes,4);normalY=normalX;bounds=normalX;
for index=1:o.constraintNodes
 current=dftpav.Corridor(seedPoses(index,:),c,o);
 normalX(index,:)=current.A(:,1)';normalY(index,:)=current.A(:,2)';bounds(index,:)=current.b';
 corridors{index}=current;
end
for i=1:n
 M=max(2,ceil(T(i)/o.pieceDuration));assert(M<=o.maximumPieces,'DFTPAV:Resource','Too many polynomial pieces.');
 left=path.s(path.cusp_indices(i));right=path.s(path.cusp_indices(i+1));mileage=left+(1:M-1)'/M*(right-left);r=cp.ArcPose(path.geometry.start,path.geometry.primitives,mileage);points=r(:,1:2);ids=numel(z)+(1:numel(points));z=[z;points(:)]; %#ok<AGROW>
 [~,sys]=dftpav.MinimumJerk(zeros(M-1,2),[0 0],[0 0],[0 0],[0 0],1);
 segments{i}=struct('M',M,'waypoint_indices',ids,'gear',path.gear(path.cusp_indices(i)),'system',sys);
end
timeIndices=numel(z)+(1:n);tau=zeros(n,1);large=T>1;tau(large)=sqrt(2*T(large)-1)-1;tau(~large)=1-sqrt(2./T(~large)-1);z=[z;tau];
cuspPoints=[path.x(path.cusp_indices(2:end-1)) path.y(path.cusp_indices(2:end-1))];positionIndices=numel(z)+(1:numel(cuspPoints));z=[z;cuspPoints(:)];
angleIndices=numel(z)+(1:n-1);z=[z;path.theta(path.cusp_indices(2:end-1))];
problem=struct('segments',{segments},'time_indices',timeIndices,'position_indices',positionIndices,'angle_indices',angleIndices,'caseData',c,'options',o, ...
 'start',[path.x(1) path.y(1) path.theta(1)],'goal',[path.x(end) path.y(end) path.theta(end)],'initial_native_time_s',sum(T), ...
 'fraction',fraction,'corridors',{corridors},'seed_poses',seedPoses, ...
 'normal_x',normalX,'normal_y',normalY,'bounds',bounds);
end
