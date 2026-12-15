function [cost,grad,J,Q,t,E]=Potential(root,U,h,sgn,target,v,body,polygons,o)
cp.Budget('check');
if nargout>1,[Q,t,E]=kdf.Rollout(root,U,h,sgn,v,o.deformStep);else,[Q,t]=kdf.Rollout(root,U,h,sgn,v,o.deformStep);end
error=Q(end,:)-target;error(3)=atan2(sin(error(3)),cos(error(3)));
if ~isfield(o,'meshTimes')
 grids=kdf.MeshOptions(o,h,[]);o=grids{1};
end
[samples,indices,commands,remainder]=kdf.MeshStates(Q,t,U,h,sgn,v,o);
gap=cc_steer_mex('clearance',samples(:,1:3),body,polygons,o.potentialRange+1);p=max(0,o.potentialRange-gap);
weights=o.meshWeights;
cost=.5*sum(error.^2)+.5*o.potentialWeight*sum(weights.*p.^2);
if any(gap<=o.margin),cost=inf;end
if nargout==1,return;end
J=E(:,:,end);grad=J'*error';
active=find(p>0);DQ=zeros(numel(active),5);
for k=1:3
 P=samples(active,1:3);P(:,k)=P(:,k)+o.fdStep;gp=cc_steer_mex('clearance',P,body,polygons,o.potentialRange+1);
 P(:,k)=P(:,k)-2*o.fdStep;gm=cc_steer_mex('clearance',P,body,polygons,o.potentialRange+1);
 DQ(:,k)=-o.potentialWeight*p(active).*(gp-gm)/(2*o.fdStep);
end
for slot=1:numel(active)
 sample=active(slot);command=commands(sample);index=indices(sample);
 [~,stateMap,controlMap]=kdf.Step(Q(index,:),U(command,:),remainder(sample),sgn,v.lw);
 sensitivity=stateMap*E(:,:,index);
 columns=2*command-1:2*command;
 sensitivity(:,columns)=sensitivity(:,columns)+controlMap;
 grad=grad+weights(sample)*sensitivity'*DQ(slot,:)';
end
end
