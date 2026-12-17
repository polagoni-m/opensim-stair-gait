% export_coords_from_mat_v3.m
import org.opensim.modeling.*
root  = fullfile(fileparts(mfilename('fullpath')), '..'); % project root: repo checkout holding processed/ and models/ (edit to point at your data)
outDir = fullfile(root,'processed'); if ~exist(outDir,'dir'); mkdir(outDir); end
addpath(fullfile(getenv('USERPROFILE'),'Documents','OpenSim','4.5','Code','Matlab','Utilities'));  % for osimTableFromStruct [Utilities]

% Pick one Joint_Kinematics MAT
[kinF, kinP] = uigetfile('*.mat','Select a Joint_Kinematics MAT');
KS  = load(fullfile(kinP,kinF));
JK  = KS.Joint_Kinematics;                      % 6x1 cell (trials)
fsK = KS.Joint_Kinematics_fs; fprintf('fs = %.1f Hz\n', fsK);

% Choose trial indices (edit if needed)
iUp = 1;     % stair ascent trial index
iDn = 2;     % stair descent trial index

% Mapping: dataset variable -> gait2392 coordinate (units)
mapping = { ...
 'pelvis_angle_tilt',      'pelvis_tilt',      'deg'
 'pelvis_angle_list',      'pelvis_list',      'deg'
 'pelvis_angle_rotation',  'pelvis_rotation',  'deg'
 'pelvis_position_tx',     'pelvis_tx',        'm'
 'pelvis_position_ty',     'pelvis_ty',        'm'
 'pelvis_position_tz',     'pelvis_tz',        'm'
 'lumbar_angle_extension', 'lumbar_extension', 'deg'
 'lumbar_angle_bending',   'lumbar_bending',   'deg'
 'lumbar_angle_rotation',  'lumbar_rotation',  'deg'
 'hip_angle_flexion_r',    'hip_flexion_r',    'deg'
 'hip_angle_adduction_r',  'hip_adduction_r',  'deg'
 'hip_angle_rotation_r',   'hip_rotation_r',   'deg'
 'knee_angle_flexion_r',   'knee_angle_r',     'deg'
 'ankle_angle_flexion_r',  'ankle_angle_r',    'deg'
 'hip_angle_flexion_l',    'hip_flexion_l',    'deg'
 'hip_angle_adduction_l',  'hip_adduction_l',  'deg'
 'hip_angle_rotation_l',   'hip_rotation_l',   'deg'
 'knee_angle_flexion_l',   'knee_angle_l',     'deg'
 'ankle_angle_flexion_l',  'ankle_angle_l',    'deg' };

function S = selectStruct(Jtrial, mapping)
    if iscell(Jtrial)
        for k = 1:numel(Jtrial)
            if isstruct(Jtrial{k})
                if any(cellfun(@(nm) isfield(Jtrial{k},nm), mapping(:,1)))
                    S = Jtrial{k}; return
                end
            end
        end
        error('No struct with mapped fields found in this trial.');
    elseif isstruct(Jtrial)
        S = Jtrial;
    else
        error('Unexpected trial type: %s', class(Jtrial));
    end
end

function outPath = writeCoords(JK, idx, mapping, fs, outBase, outDir)
    import org.opensim.modeling.*
    S = selectStruct(JK{idx}, mapping);

    % Determine N and time vector
    probe = [];
    for r = 1:size(mapping,1)
        if isfield(S, mapping{r,1}), probe = S.(mapping{r,1})(:); break; end
    end
    assert(~isempty(probe), 'No mapped fields present.');
    N = numel(probe);
    t = (0:N-1)'/fs;                           % seconds at 200 Hz

    % Build MATLAB struct for osimTableFromStruct
    T = struct(); T.time = t;
    for r = 1:size(mapping,1)
        src = mapping{r,1}; dst = mapping{r,2}; unit = mapping{r,3};
        if isfield(S, src)
            v = S.(src)(:);
            if strcmpi(unit,'deg'), v = v*pi/180; end  % radians
            T.(dst) = v;
        end
    end

    % Convert struct -> OpenSim TimeSeriesTable and write
    tab = osimTableFromStruct(T);              % MATLAB Utility
    outPath = fullfile(outDir, [outBase '_coordinates.sto']);
    STOFileAdapter().write(tab, outPath);      % writes .sto/.mot
    fprintf('Wrote %s (%d rows x %d cols)\n', outPath, N, numel(fieldnames(T))-1);
end

coordsUp = writeCoords(JK, iUp, mapping, fsK, 'stairUp',  outDir);
coordsDn = writeCoords(JK, iDn, mapping, fsK, 'stairDown',outDir);
