function maxError = export_beam_fis(fisFile, headerFile, n)
% Export FUzzy_Controller's two-input, one-output FIS to a C lookup table.
% Run with no arguments to choose the source and destination files.
% The default uses explicit axes at membership breakpoints when accurate.
% Pass n to force a uniform n-by-n grid for the older table format.
% maxError is measured on a dense grid and at the centers of the table cells.
maxError = [];
here = fileparts(mfilename('fullpath'));
if isempty(which('readfis')) || isempty(which('evalfis'))
    error('beam:toolbox','Fuzzy Logic Toolbox is required (readfis, evalfis).');
end
if nargin < 1 || isempty(fisFile)
    startDir = 'A:\HK261\NMĐKTM\BTL\Ball and Beam\Car_and_Beam';
    if ~isfolder(startDir), startDir = pwd; end
    [name,folder] = uigetfile('*.fis','Select Fuzzy.fis used by FUzzy_Controller', ...
                             fullfile(startDir,'Fuzzy.fis'));
    if isequal(name,0), return; end
    fisFile = fullfile(folder,name);
end
fis = readfis(fisFile);
if ~isa(fis,'sugfis') || numel(fis.Inputs) ~= 2 || numel(fis.Outputs) ~= 1
    error('beam:architecture','Use Fuzzy.fis: type-1 Sugeno, inputs E and DE, one output u.');
end
eRange = fis.Inputs(1).Range;
dRange = fis.Inputs(2).Range;
if ~(strcmpi(fis.Inputs(1).Name,'e') && strcmpi(fis.Inputs(2).Name,'de') ...
        && isequal(eRange(:)',[-1 1]) && isequal(dRange(:)',[-1 1]))
    error('beam:inputs','Expected input 1 e and input 2 de, both with range [-1 1].');
end
if nargin < 2 || isempty(headerFile)
    inc = fullfile(here,'Core','Inc');
    if ~isfolder(inc), inc = fullfile(fileparts(here),'Core','Inc'); end
    if ~isfolder(inc), inc = pwd; end
    [name,folder] = uiputfile('*.h','Save beam_fis_table.h in the active Keil project Core/Inc', ...
                             fullfile(inc,'beam_fis_table.h'));
    if isequal(name,0), return; end
    headerFile = fullfile(folder,name);
end
autoGrid = nargin < 3 || isempty(n);
if autoGrid
    gridSizes = [5 9 17 33 65 81];
else
    validateattributes(n,{'numeric'},{'real','finite','scalar','integer','>=',3,'<=',81});
    gridSizes = n;
end
outPath = char(headerFile);
[outDir,stem,ext] = fileparts(outPath);
if isempty(outDir), outDir = pwd; end
if ~isfolder(outDir) || ~strcmpi([stem ext],'beam_fis_table.h')
    error('beam:destination','Choose an existing folder and the output name beam_fis_table.h.');
end
options = evalfisOptions;
options.NoRuleFiredMessage = 'error';
optsInput = [-0.5 0; 0 0; 0.5 0; 0 -0.5; 0 0.5];
probe = evalfis(fis,optsInput,options);
fprintf('FIS %s: %s, %s -> %s (%d rules)\n',char(fisFile), ...
        fis.Inputs(1).Name,fis.Inputs(2).Name,fis.Outputs(1).Name,numel(fis.Rules));
fprintf('u at [-.5 0], [0 0], [.5 0], [0 -.5], [0 .5]: %s\n',mat2str(probe.',6));

tolerance = 1e-3;  % normalized u, measured at the validation points
explicitAxes = false;
if autoGrid
    eAxis = membershipKnots(fis.Inputs(1));
    dAxis = membershipKnots(fis.Inputs(2));
    if ~isempty(eAxis) && ~isempty(dAxis)
        % Keep MF breakpoints in the grid as it is refined.
        for parts = [1 2 4 8 16]
            eRefined = subdivide(eAxis,parts);
            dRefined = subdivide(dAxis,parts);
            if numel(eRefined) > 81 || numel(dRefined) > 81, break; end
            [table,maxError] = sampleTable(fis,eRefined,dRefined,options);
            if maxError <= tolerance
                eAxis = eRefined;
                dAxis = dRefined;
                explicitAxes = true;
                break;
            end
        end
    end
end
if ~explicitAxes
    for n = gridSizes
        eAxis = linspace(-1,1,n);
        dAxis = eAxis;
        [table,maxError] = sampleTable(fis,eAxis,dAxis,options);
        if maxError <= tolerance, break; end
    end
end
[nE,nD] = size(table);
if maxError > tolerance
    warning('beam:gridAccuracy', ...
        'Sampled error %.6g exceeds %.3g at %d x %d. Check the FIS and PWM tolerance before using this table.', ...
        maxError,tolerance,nE,nD);
end

tmp = [tempname(outDir) '.h'];
cleanup = onCleanup(@() removeTemp(tmp)); %#ok<NASGU>
f = fopen(tmp,'wt');
assert(f>=0,'Cannot create a temporary header in the output directory.');
try
    fprintf(f,'/* Axes: e (rows), de (columns). Generated from FIS %s. */\n',fis.Name);
    fprintf(f,'#ifndef BEAM_FIS_TABLE_H\n#define BEAM_FIS_TABLE_H\n');
    fprintf(f,'#define BB_HAS_FIS 1\n#define BB_FIS_OUTPUTS 1\n');
    if explicitAxes
        fprintf(f,'#define BB_FIS_EXPLICIT_AXES 1\n#define BB_GRID_E_N %dU\n#define BB_GRID_DE_N %dU\n',nE,nD);
    else
        fprintf(f,'#define BB_GRID_N %dU\n',nE);
    end
    fprintf(f,'#define BB_E_LOW (%.9ef)\n#define BB_E_HIGH (%.9ef)\n',eRange);
    fprintf(f,'#define BB_DE_LOW (%.9ef)\n#define BB_DE_HIGH (%.9ef)\n',dRange);
    if explicitAxes
        fprintf(f,'static const float bb_e_axis[BB_GRID_E_N] = ');
        writeVector(f,eAxis);
        fprintf(f,';\nstatic const float bb_de_axis[BB_GRID_DE_N] = ');
        writeVector(f,dAxis);
        fprintf(f,';\nstatic const float bb_table_1[BB_GRID_E_N][BB_GRID_DE_N] = {\n');
    else
        fprintf(f,'static const float bb_table_1[BB_GRID_N][BB_GRID_N] = {\n');
    end
    for i = 1:nE
        fprintf(f,'    ');
        writeVector(f,table(i,:));
        fprintf(f,',\n');
    end
    fprintf(f,'};\n#endif\n');
    [msg,err] = ferror(f);
    if err ~= 0, error('beam:write','%s',msg); end
catch ex
    fclose(f);
    rethrow(ex);
end
assert(fclose(f)==0,'Could not flush the new header.');
target = fullfile(outDir,[stem ext]);
[ok,msg] = movefile(tmp,target,'f');
if ~ok, error('beam:replace','%s',msg); end
fprintf('Saved %s | %d x %d | max sampled error in u: %.8g\n',target,nE,nD,maxError);
end

function knots = membershipKnots(input)
knots = input.Range(:).';
mfs = input.MembershipFunctions;
for k = 1:numel(mfs)
    if ~any(strcmpi(mfs(k).Type,{'trimf','trapmf'}))
        knots = [];
        return;
    end
    knots = [knots mfs(k).Parameters(:).']; %#ok<AGROW>
end
knots = unique(knots(knots >= input.Range(1) & knots <= input.Range(2)));
% Preserve decimal MF breakpoints when sampling. The C axes must still
% stay strictly increasing after conversion to float.
if numel(knots) > 81 || any(diff(single(knots)) <= 0)
    knots = [];
end
end

function axis = subdivide(knots,parts)
intervals = knots(1:end-1) + (0:parts-1)' / parts .* diff(knots);
axis = [intervals(:).' knots(end)];
end

function [table,maxError] = sampleTable(fis,eAxis,dAxis,options)
[E,D] = ndgrid(eAxis,dAxis);
table = reshape(single(evalfis(fis,[E(:) D(:)],options)),numel(eAxis),numel(dAxis));
assert(all(isfinite(table(:))),'The FIS returned a non-finite output.');
maxError = bb_fis_tools.beam_fis_grid_error(fis,eAxis,dAxis,table,options);
end

function writeVector(f,v)
fprintf(f,'{');
fprintf(f,'%.9ef, ',v(1:end-1));
fprintf(f,'%.9ef}',v(end));
end

function removeTemp(path)
if isfile(path), delete(path); end
end
