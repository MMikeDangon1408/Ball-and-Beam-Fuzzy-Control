function report = verify_beam_fis(fisFile,headerFile)
% Compare the contents of the active C header on disk with MATLAB evalfis.
fis = readfis(fisFile);
h = fileread(headerFile);
assert(numel(fis.Inputs)==2 && numel(fis.Outputs)==1,'Select the direct controller FIS.');
assert(macroValue(h,'BB_HAS_FIS')==1 && macroValue(h,'BB_FIS_OUTPUTS')==1, ...
       'The header must enable FIS and declare one output.');
assert(isequal([macroValue(h,'BB_E_LOW'),macroValue(h,'BB_E_HIGH')],[-1 1]) ...
    && isequal([macroValue(h,'BB_DE_LOW'),macroValue(h,'BB_DE_HIGH')],[-1 1]) ...
    && isequal(fis.Inputs(1).Range(:)',[-1 1]) && isequal(fis.Inputs(2).Range(:)',[-1 1]), ...
    'Expected [-1 1] on both inputs.');
explicit = ~isempty(regexp(h,'(?m)^#define[ \t]+BB_FIS_EXPLICIT_AXES[ \t]+1[ \t]*\r?$','once'));
report.direct = ~isempty(regexp(h,'(?m)^#define\s+BB_FIS_MF\s+1\s*$','once'));
if report.direct
    [~, report.maxAbsNode] = bb_fis_tools.direct_header(fis,h,false);
    assert(report.maxAbsNode==0,'Hàm thuộc hoặc hằng số luật trong FIS lệch header C.');
    report.maxAbsInterpolated = NaN;
    return;
end
if explicit
    nE = readCount(h,'BB_GRID_E_N');
    nD = readCount(h,'BB_GRID_DE_N');
    eAxis = readArray(h,'bb_e_axis','\[BB_GRID_E_N\]',nE);
    dAxis = readArray(h,'bb_de_axis','\[BB_GRID_DE_N\]',nD);
    dims = '\[BB_GRID_E_N\]\[BB_GRID_DE_N\]';
    assert(isequal(eAxis([1 end]),[-1 1]) && all(diff(eAxis)>0) ...
        && isequal(dAxis([1 end]),[-1 1]) && all(diff(dAxis)>0), ...
        'Explicit axes must increase strictly from -1 to 1.');
else
    nE = readCount(h,'BB_GRID_N');
    nD = nE;
    eAxis = linspace(-1,1,nE);
    dAxis = eAxis;
    dims = '\[BB_GRID_N\]\[BB_GRID_N\]';
end
table = reshape(readArray(h,'bb_table_1',dims,nE*nD),nD,nE).';
[E,D] = ndgrid(eAxis,dAxis);
options = evalfisOptions;
options.NoRuleFiredMessage = 'error';
reference = evalfis(fis,[E(:) D(:)],options);
report.maxAbsNode = max(abs(double(table(:))-reference));
report.maxAbsInterpolated = bb_fis_tools.beam_fis_grid_error(fis,eAxis,dAxis,table,options);
fprintf('%d x %d | node error: %.8g | sampled interpolation error: %.8g\n', ...
        nE,nD,report.maxAbsNode,report.maxAbsInterpolated);
assert(report.maxAbsNode <= 5e-7,'The C header and this FIS disagree at the grid nodes.');
assert(report.maxAbsInterpolated <= 1e-3, ...
       'The table is too coarse between grid nodes. Export the FIS again without a forced grid size.');
end

function count = readCount(h,name)
count = macroValue(h,name);
validateattributes(count,{'numeric'},{'real','finite','scalar','integer','>=',2,'<=',81});
end

function data = readArray(h,name,dims,count)
body = regexp(h,['(?s)' name dims '\s*=\s*\{(.*?)\};'],'tokens','once');
assert(~isempty(body),'Missing array %s.',name);
numbers = regexp(body{1},'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?(?=f)','match');
assert(numel(numbers)==count,'Unexpected number of initializers in %s.',name);
data = double(single(str2double(numbers(:).')));
end

function value = macroValue(h,name)
pat = ['(?m)^#define\s+' name '[ \t]+\(?([-+\.\dEe]+)[uUfF]?\)?[ \t]*\r?$'];
tok = regexp(h,pat,'tokens','once');
assert(~isempty(tok),'Cannot read macro %s.',name);
value = str2double(tok{1});
end
