function arcs=Reverse(arcs)
cp.Budget('check');
arcs=flipud(arcs);arcs(:,1)=-arcs(:,1);
end
