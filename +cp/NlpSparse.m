function field = NlpSparse(keys,values)
% Explicit index rows for a sparse array or an index set (no values).
assert(isnumeric(keys)&&isreal(keys)&&all(isfinite(keys)&keys==fix(keys),'all'));
field=struct('keys',keys,'rank',size(keys,2));
if nargin==2
    assert(isreal(values)&&all(isfinite(values),'all')&&numel(values)==size(keys,1));
    field.values=values(:);
end
end
