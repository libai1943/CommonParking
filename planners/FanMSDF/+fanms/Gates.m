function [U,W,F]=Gates(c,z,o)
% Coordinate choice: local d points from vehicle toward obstacle, local s
% tangent, preserving handedness. No single global road axis fits all gears.
% The initial projected gap selects axes only. There are NO free separating
% planes or hyperplane inequalities in the NLP.
v=c.vehicle;B=[v.lw+v.lf v.lb/2;-v.lr v.lb/2;-v.lr -v.lb/2;v.lw+v.lf -v.lb/2];
K=[2 3 4 1];ed=B(K,:)-B;bn=[ed(:,2) -ed(:,1)]./vecnorm(ed,2,2);
rad=vecnorm(B,2,2);delta=sqrt(2)*o.band+2*rad*sin(o.turn/2);
polys=parking.PolygonData(c);N=size(z,1);M=polys.count;
U=zeros(N*sum(cellfun(@(p)size(p,1),polys.vertices))*4,9);
W=zeros(size(U,1),11);ia=0;ib=0;F=zeros(N,M,3);
for m=1:M
 p=polys.vertices{m};E=size(p,1);next=[2:E 1];e=p(next,:)-p;
 normal=[e(:,2) -e(:,1)]./vecnorm(e,2,2);offset=sum(p.*normal,2);
 for i=1:N
  co=cos(z(i,3));si=sin(z(i,3));R=[co si;-si co];origin=z(i,1:2);
  car=B*R+origin;normB=bn*R;
  d=[normB;normal];d=[d;-d];G=min(p*d',[],1)-max(car*d',[],1);
  [gap,sel]=max(G);d=d(sel,:);T=[cos(.12) -sin(.12);sin(.12) cos(.12)]*[d(2);-d(1)];F(i,m,:)=[T' gap];
  % Every corner stays within delta of its initial position under the
  % explicit x,y,theta bounds. Entire distant obstacle is provably clear.
  if gap>max(delta)+o.margin,continue;end
  sv=car*T;so=p*T;
  for j=1:E
   if so(next(j))<=so(j),continue;end
   % (s increasing) direct obstacle boundary faces the vehicle.
   signed=car*normal(j,:)'-offset(j);
   for k=1:4
    if sv(k)+delta(k)<so(j)-o.tie || sv(k)-delta(k)>so(next(j))+o.tie || signed(k)>delta(k)+o.margin,continue;end
    ia=ia+1;U(ia,:)=[i-1,k,T',normal(j,:),so(j)-o.tie,so(next(j))+o.tie,offset(j)];
   end
  end
  for k=1:4
   l=K(k);
   % If approaching the opposite body edge the same switch uses reversed
   % projection order. Any missing projection is impossible in this box.
   if sv(k)+delta(k)<sv(l)-delta(l),continue;end
   for j=1:E
    if so(j)>sv(k)+delta(k) || so(j)<sv(l)-delta(l),continue;end
    dist=p(j,:)-origin;
    if dist*normB(k,:)'-bn(k,:)*B(k,:)'>o.margin+sqrt(2)*o.band+2*norm(dist)*sin(o.turn/2),continue;end
    ib=ib+1;W(ib,:)=[i-1,k,l,T',bn(k,:),bn(k,:)*B(k,:)',p(j,:),so(j)];
   end
  end
 end
end
U=U(1:ia,:);W=W(1:ib,:);
end