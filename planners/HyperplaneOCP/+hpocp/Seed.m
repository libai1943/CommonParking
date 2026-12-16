function initial=Seed(c,raw,N)
cp.Budget('check');
initial=cp.RateBoundedSeed(c,raw,N);
end
