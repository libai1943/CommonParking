function t=Parameter(piece,s)
cp.Budget('check');
s=max(0,min(piece.length,s(:)));idx=discretize(s,[-inf;piece.table_s(2:end-1);inf]);
left=piece.table_t(idx);right=piece.table_t(idx+1);base=piece.table_s(idx);remaining=s-base;
t=left+(right-left).*remaining./(piece.table_s(idx+1)-base);
for iteration=1:5
 distance=lamiraux.IntegrateLength(piece,left,t);[~,speed]=lamiraux.Evaluate(piece,t);
 t=max(left,min(right,t+(remaining-distance)./speed));
end
t(s==0)=piece.range(1);t(s==piece.length)=piece.range(2);
end
