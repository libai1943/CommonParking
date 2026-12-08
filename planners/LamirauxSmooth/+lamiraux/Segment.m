function p=Segment(a,b,v,type)
cp.Budget('check');
p=struct('type',type,'a',a,'b',b,'v',v,'range',[0 1],'length',NaN,'table_t',[],'table_s',[]);
end
