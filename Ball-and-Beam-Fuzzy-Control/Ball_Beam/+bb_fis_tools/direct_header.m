function [header, errorMax] = direct_header(fis, header, write)
% Check or regenerate the arrays consumed by the BB_FIS_MF inference branch.
[mf, rules] = bb_fis_tools.editor_data(fis);
assert(isequal(size(rules),[5 5]) && ~isempty(regexp(header, ...
    '(?m)^#define\s+BB_GRID_N\s+5[Uu]?\s*$', 'once')), ...
    'Firmware BB_FIS_MF yêu cầu đúng 5 hàm thuộc mỗi ngõ vào.');
parameters = {zeros(5,4),zeros(5,4)};
for axis = 1:2
    for i = 1:5
        p = mf{axis}(i,:);
        knots = bb_fis_tools.mf_parameters(p{:});
        if numel(knots)==3, knots = knots([1 2 2 3]); end
        parameters{axis}(i,:) = double(single(knots));
    end
    knots = unique([-1; 1; parameters{axis}(:)]);
    knots = knots(knots>=-1 & knots<=1);
    points = [knots; (knots(1:end-1)+knots(2:end))/2];
    coverage = zeros(size(points));
    for i = 1:5
        p = parameters{axis}(i,:);
        assert(all(isfinite(p)) && p(1)<p(4),'Hàm thuộc suy biến sau khi đổi sang float C.');
        coverage = coverage + trapmf(points,p);
    end
    assert(all(coverage>0),'Các hàm thuộc phải phủ miền [-1, 1].');
end
outputs = cellfun(@str2double,mf{3}(:,3));
[~,indices] = ismember(rules,mf{3}(:,1));
ruleValues = double(single(reshape(outputs(indices(:)),size(indices))));
names = {'bb_mf_e','bb_mf_de','bb_table_1'};
arrays = [parameters {ruleValues}];
errorMax = 0;
for i = 1:numel(names)
    name = names{i};
    dims = '\[5\]\[4\]';
    if i==3, dims = '\[BB_GRID_N\]\[BB_GRID_N\]'; end
    prefix = ['(?m)^[ \t]*static[ \t]+const[ \t]+float[ \t]+' name dims '\s*=\s*\{'];
    [first,last] = regexp(header,prefix,'once');
    assert(~isempty(first),'Thiếu mảng %s.',name);
    bodyEnd = regexp(header(last+1:end),'\};','once') + last;
    assert(~isempty(bodyEnd),'Mảng %s chưa có dấu kết thúc.',name);
    array = arrays{i};
    body = header(last+1:bodyEnd-1);
    body = regexprep(body,'(?s)/\*.*?\*/|(?m)//[^\r\n]*','');
    tokens = regexp(body,'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?(?=[fF])','match');
    assert(numel(tokens)==numel(array),'Sai số phần tử của mảng %s.',name);
    existing = double(single(str2double(tokens)));
    errorMax = max(errorMax,max(abs(existing-reshape(array.',1,[]))));
    if write && any(existing~=reshape(array.',1,[]))
        rows = strings(size(array,1),1);
        for j = 1:size(array,1)
            values = compose('%.9ef',array(j,:));
            rows(j) = "    {" + join(values,", ") + "},";
        end
        header = [header(1:last) newline char(join(rows,newline)) newline header(bodyEnd:end)];
    end
end
end
