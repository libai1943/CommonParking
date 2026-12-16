function q=Profile(p,v,N,dense)
% Bounded speed along reconstructed CG geometry. Piecewise linear curvature
% is integrated in signed mileage. Stationary steering takes physical time.
runs=p.geometry.runs;last=0;clock=0;events=0;
for j=1:numel(runs)
 z=runs{j};k=z.k;h=z.step;sl=diff(k)/h;phi=atan(v.lw*k);
 z.last=last;z.t0=clock;z.t1=clock+abs(phi(1)-last)/v.wmax;
 low=min(abs(k(1:end-1)),abs(k(2:end)));low(k(1:end-1).*k(2:end)<=0)=0;
 cap=min(v.vmax,v.wmax*(1+(v.lw*low).^2)./max(1e-12,v.lw*abs(sl)));
 w=min([0;cap],[cap;0]);
 for m=2:numel(w),w(m)=min(w(m),sqrt(w(m-1)^2+2*v.a_accel*h));end
 for m=numel(w)-1:-1:1,w(m)=min(w(m),sqrt(w(m+1)^2+2*v.a_brake*h));end
 dt=2*h./(w(1:end-1)+w(2:end));
 z.time=z.t1+[0;cumsum(dt)];z.w=w;z.acc=diff(w)./dt;z.sl=sl;
 events=[events;z.time];clock=z.time(end);last=phi(end);runs{j}=z;
end
t=linspace(0,clock,N)';
if dense
 events=unique(events);
 t=sort([events;t(abs(interp1(events,events,t,'nearest')-t)>1e-9)]);
end
x=t*0;y=x;theta=x;phi=x;vel=x;acc=x;omega=x;
for j=1:numel(runs)
 z=runs{j};d=z.gear;idx=t>=z.t0 & t<z.t1;
 if any(idx)
  x(idx)=z.x(1);y(idx)=z.y(1);theta(idx)=z.theta(1);
  rate=(atan(v.lw*z.k(1))-z.last)/(z.t1-z.t0);
  phi(idx)=z.last+(t(idx)-z.t0)*rate;omega(idx)=rate;
 end
 idx=t>=z.t1 & (t<z.time(end)|j==numel(runs));
 if ~any(idx),continue;end
 m=discretize(t(idx),z.time);dt=t(idx)-z.time(m);
 u=z.w(m)+z.acc(m).*dt;dist=dt.*(u+z.w(m))/2;
 k=z.k(m);dk=z.sl(m);
 th=z.theta(m);mid=th+d*dist.*(k/2+dk.*dist/8);
 angle=th+d*dist.*(k+dk.*dist/2);
 x(idx)=z.x(m)+d*dist.*(cos(th)+4*cos(mid)+cos(angle))/6;
 y(idx)=z.y(m)+d*dist.*(sin(th)+4*sin(mid)+sin(angle))/6;
 theta(idx)=angle;vel(idx)=d*u;acc(idx)=d*z.acc(m);
 k=k+dk.*dist;phi(idx)=atan(v.lw*k);omega(idx)=v.lw*dk.*u./(1+(v.lw*k).^2);
end
vel([1 end])=0;acc(end)=0;omega(end)=0;
assert(max(abs(omega))<=v.wmax+1e-7 && max(abs(phi))<=v.phimax+1e-7 && abs(phi(1))<=1e-8);
q=struct('t',t,'x',x,'y',y,'theta',theta,'v',vel,'phi',phi,'a',acc,'omega',omega);
end
