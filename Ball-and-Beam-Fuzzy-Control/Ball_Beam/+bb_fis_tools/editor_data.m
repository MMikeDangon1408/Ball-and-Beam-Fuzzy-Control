function [memberships, rules] = editor_data(fis)
% Read the complete, unit-weight AND rule matrix used by this firmware.
assert(isa(fis,'sugfis') && numel(fis.Inputs)==2 && numel(fis.Outputs)==1, ...
    'Chọn FIS Sugeno với hai ngõ vào e, de và một ngõ ra.');
assert(strcmpi(fis.Inputs(1).Name,'e') && strcmpi(fis.Inputs(2).Name,'de') ...
    && isequal(fis.Inputs(1).Range,[-1 1]) && isequal(fis.Inputs(2).Range,[-1 1]) ...
    && isequal(fis.Outputs.Range,[-1 1]), ...
    'Miền chuẩn hóa của e, de và ngõ ra phải là [-1, 1].');
assert(strcmpi(fis.AndMethod,'prod') && strcmpi(fis.DefuzzificationMethod,'wtaver'), ...
    'FIS phải dùng AND prod và giải mờ wtaver.');

variables = {fis.Inputs(1),fis.Inputs(2),fis.Outputs};
memberships = cell(1,3);
for axis = 1:3
    functions = variables{axis}.MembershipFunctions;
    assert(~isempty(functions),'Biến FIS nào cũng phải có hàm liên thuộc.');
    rows = cell(numel(functions),3);
    for k = 1:numel(functions)
        kind = lower(char(functions(k).Type));
        if axis <= 2
            assert(ismember(kind,{'trimf','trapmf'}),'Ngõ vào chỉ hỗ trợ trimf và trapmf.');
        else
            assert(strcmp(kind,'constant'),'Ngõ ra Sugeno chỉ hỗ trợ hằng số.');
        end
        rows(k,:) = {char(functions(k).Name), kind, ...
            strtrim(sprintf('%.15g ',functions(k).Parameters))};
    end
    assert(numel(unique(rows(:,1))) == size(rows,1),'Tên các hàm liên thuộc phải khác nhau.');
    memberships{axis} = rows;
end

matrixSize = [size(memberships{1},1) size(memberships{2},1)];
assert(numel(fis.Rules) == prod(matrixSize),'Cần một luật cho mỗi cặp hàm e và de.');
rules = cell(matrixSize);
for k = 1:numel(fis.Rules)
    rule = fis.Rules(k);
    e = rule.Antecedent(1);
    de = rule.Antecedent(2);
    u = rule.Consequent;
    assert(e >= 1 && e <= matrixSize(1) && de >= 1 && de <= matrixSize(2) ...
        && u >= 1 && u <= size(memberships{3},1) && rule.Connection == 1 && rule.Weight == 1, ...
        'Bảng luật yêu cầu luật AND với trọng số 1 và ba chỉ số MF dương.');
    assert(isempty(rules{e,de}),'Phát hiện hai luật có cùng cặp e và de.');
    rules{e,de} = memberships{3}{u,1};
end
end
