function id = bb_fis_id(fisFile)
% SHA-256 of the file bytes as lowercase hexadecimal.
fid = fopen(fisFile,'rb');
assert(fid >= 0,'Không thể đọc tệp %s.', fisFile);
closeFile = onCleanup(@() fclose(fid)); %#ok<NASGU>
assert(fseek(fid,0,'eof') == 0,'Không thể đọc kích thước tệp %s.', fisFile);
sizeBytes = ftell(fid);
assert(sizeBytes >= 0 && fseek(fid,0,'bof') == 0,'Không thể đọc tệp %s.', fisFile);
bytes = fread(fid,sizeBytes,'*uint8');
assert(numel(bytes) == sizeBytes,'Không thể đọc đủ dữ liệu từ %s.', fisFile);
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(typecast(bytes,'int8'));
id = lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end
