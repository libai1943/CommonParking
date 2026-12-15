function [poses,distance,owners]=AtFractions(path,speed,fractions)
time=fractions(:)*speed.t(end);
interval=discretize(time,[-Inf;speed.t(2:end-1);Inf]);
delta=time-speed.t(interval);
distance=speed.s(interval)+speed.v(interval).*delta+.5*speed.a(interval).*delta.^2+speed.jerk(interval).*delta.^3/6;
assert(min(distance)>-1e-6&&max(distance)<path.s(end)+1e-6);
distance=max(0,min(path.s(end),distance));
distance(fractions==0)=0;
distance(fractions==1)=path.s(end);
poses=interp1(path.s,[path.x path.y path.theta],distance);
owners=discretize(distance,[-Inf;path.s(2:end-1);Inf]);
end
