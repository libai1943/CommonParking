function d=Distance(Q,q,scale)
cp.Budget('check');
e=Q-q;e(:,3)=atan2(sin(e(:,3)),cos(e(:,3)));d=max(abs(e).*scale,[],2);
end
