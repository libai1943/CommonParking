function J=Jacobian(z,r,b,env,o,pattern,colors)
cp.Budget('check');
J=spalloc(numel(r),numel(z),nnz(pattern));h=o.finiteDifferenceStep*(1+abs(z));
for color=1:max(colors)
 ids=find(colors==color);if isempty(ids),continue;end
 plus=z;minus=z;plus(ids)=plus(ids)+h(ids);minus(ids)=minus(ids)-h(ids);change=(teb.Residual(plus,b,env,o)-teb.Residual(minus,b,env,o))/2;
 [row,col]=find(pattern(:,ids));J=J+sparse(row,ids(col),change(row)./h(ids(col)),numel(r),numel(z));
end
end
