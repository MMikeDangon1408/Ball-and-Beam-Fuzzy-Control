function [report, id, backup] = sync_to_keil(fis,projectRoot,expectedIds)
% Validate both staged files and keep backups before replacing the pair.
[files,ids] = bb_fis_tools.keil_files(projectRoot);
assert(~isempty(ids{2}),'Chọn thư mục Keil có Core/Inc/beam_fis_table.h.');
assert(isequal(ids,expectedIds),'Tệp trong Keil đã thay đổi. Hãy tải lại trước khi ghi.');

stage = tempname(projectRoot);
[ok,message] = mkdir(stage);
assert(ok,'%s',message);
stagedFis = fullfile(stage,'Fuzzy.fis');
stagedHeader = fullfile(stage,'beam_fis_table.h');
cleanup = onCleanup(@() removeStage(stage,stagedFis,stagedHeader)); %#ok<NASGU>
fis.Name = 'Fuzzy';
writeFIS(fis,stagedFis);
sourceHeader = fileread(files{2});
if ~isempty(regexp(sourceHeader,'(?m)^#define\s+BB_FIS_MF\s+1\s*$','once'))
    % Preserve the direct-inference contract used by the selected C project.
    candidateHeader = bb_fis_tools.direct_header(readfis(stagedFis),sourceHeader,true);
    writeHeader(stagedHeader,candidateHeader);
else
    evalc('bb_fis_tools.export_beam_fis(stagedFis,stagedHeader);');
end
id = bb_fis_id(stagedFis);
writeMarker(stagedHeader,id);
evalc('report = bb_fis_tools.verify_beam_fis(stagedFis,stagedHeader);');

[~,beforeCommit] = bb_fis_tools.keil_files(projectRoot);
assert(isequal(beforeCommit,expectedIds),'Tệp trong Keil đã thay đổi trong lúc tạo bảng. Hãy tải lại.');
backupParent = fullfile(projectRoot,'fis_backups');
[ok,message] = mkdir(backupParent);
assert(ok,'%s',message);
[~,token] = fileparts(stage);
backup = fullfile(backupParent,[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_' token]);
[ok,message] = mkdir(backup);
assert(ok,'%s',message);
copies = {fullfile(backup,'Fuzzy.fis'), fullfile(backup,'beam_fis_table.h')};
for k = 1:numel(files)
    if ~isempty(ids{k})
        [ok,message] = copyfile(files{k},copies{k});
        assert(ok,'%s',message);
    end
end

try
    [ok,message] = movefile(stagedHeader,files{2},'f');
    assert(ok,'%s',message);
    [ok,message] = movefile(stagedFis,files{1},'f');
    assert(ok,'%s',message);
catch exception
    try
        for k = 1:numel(files)
            if isfile(copies{k})
                [ok,message] = copyfile(copies{k},files{k},'f');
                assert(ok,'%s',message);
            elseif isfile(files{k})
                delete(files{k});
            end
        end
    catch rollback
        error('beam:rollback','Lỗi cập nhật (%s), lỗi khôi phục (%s). Bản sao lưu ở %s.', ...
            exception.message,rollback.message,backup);
    end
    rethrow(exception);
end
end

function removeStage(stage,fisFile,headerFile)
if isfile(fisFile), delete(fisFile); end
if isfile(headerFile), delete(headerFile); end
rmdir(stage);
end

function writeMarker(headerFile,id)
source = fileread(headerFile);
source = regexprep(source,'(?m)^#define[ \t]+BB_FIS_ID[ \t]+[^\r\n]*\r?\n','');
macro = sprintf('#define BB_HAS_FIS 1\n#define BB_FIS_ID "%s"',id);
source = strrep(source,'#define BB_HAS_FIS 1',macro);
writeHeader(headerFile,source);
end

function writeHeader(headerFile,source)
f = fopen(headerFile,'wb');
assert(f>=0,'Không thể ghi bảng FIS tạm.');
cleanup = onCleanup(@() fclose(f)); %#ok<NASGU>
bytes = unicode2native(source,'UTF-8');
assert(fwrite(f,bytes,'uint8')==numel(bytes),'Không thể ghi đủ dữ liệu bảng FIS tạm.');
end
