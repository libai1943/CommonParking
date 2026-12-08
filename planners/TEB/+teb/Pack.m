function z=Pack(b)
cp.Budget('check');
z=[reshape(b.pose(2:end-1,:)',[],1);b.dt];
end
