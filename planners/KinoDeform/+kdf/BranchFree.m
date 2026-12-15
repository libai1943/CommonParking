function ok=BranchFree(root,U,h,sgn,v,body,polygons,o)
cp.Budget('check');
ok=false;if any(abs(U(:,1))>v.amax+1e-10)||any(abs(U(:,2))>v.wmax+1e-10),return;end
[Q,t]=kdf.Rollout(root,U,h,sgn,v,o.deformStep);
boundaries=[0;cumsum(ceil(h(:)/o.deformStep))]+1;
for i=1:size(U,1)
 indices=boundaries(i):boundaries(i+1);
 if ~kdf.Free(Q(indices,:),t(indices),U(i,:),sgn,body,polygons,v,o),return;end
end
ok=true;
end
