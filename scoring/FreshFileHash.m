function digest=FreshFileHash(path)
% SHA-256 over the unmodified serialized file, in bounded memory.
f=fopen(path,'rb');assert(f>=0,'Cannot read %s.',path);
closer=onCleanup(@()fclose(f)); %#ok<NASGU>
md=java.security.MessageDigest.getInstance('SHA-256');
while true
 block=fread(f,1024*1024,'*int8');
 if isempty(block),break;end
 md.update(block);
end
assert(feof(f),'Read error in %s.',path);
digest=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
end
