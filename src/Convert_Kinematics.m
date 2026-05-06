%% 1. SETUP AND LOAD
clear; clc;
load('Joint_Kinematics1.mat');

% Extract Trial 1
trialData = Joint_Kinematics{1}{1}; 
nRows = length(trialData.pelvis_angle_tilt);
time = (0:nRows-1)' / 200;

%% 2. UNIT CORRECTION
% Detect if positions are in Millimeters or Meters
if max(abs(trialData.pelvis_position_ty)) > 3.0 
    scaleFactor = 0.001; % Convert MM to M
else
    scaleFactor = 1.0;
end

%% 3. SMART AXIS SWAP (Fixed for Base MATLAB)
% We calculate range using max - min (works without toolboxes)
rangeX = max(trialData.pelvis_position_tx) - min(trialData.pelvis_position_tx);
rangeZ = max(trialData.pelvis_position_tz) - min(trialData.pelvis_position_tz);

if rangeZ > rangeX
    fprintf('Detected Forward Motion in Z-Axis. SWAPPING X and Z...\n');
    % Swap: MATLAB Z becomes OpenSim X (Forward)
    %       MATLAB X becomes OpenSim Z (Lateral)
    raw_tx = trialData.pelvis_position_tz * scaleFactor; % Z -> X
    raw_ty = trialData.pelvis_position_ty * scaleFactor;
    raw_tz = trialData.pelvis_position_tx * scaleFactor; % X -> Z
else
    fprintf('Detected Forward Motion in X-Axis. No swap needed.\n');
    raw_tx = trialData.pelvis_position_tx * scaleFactor;
    raw_ty = trialData.pelvis_position_ty * scaleFactor;
    raw_tz = trialData.pelvis_position_tz * scaleFactor;
end

%% 4. OFFSET CORRECTION
% Shift starting position to (0,0) and height to 1.1m
offsetX = 0 - raw_tx(1);
offsetY = 0.98 - raw_ty(1); 
offsetZ = 0 - raw_tz(1);

fprintf('Shifting Start to: X=0, Y=1.10, Z=0\n');

%% 5. BUILD THE TABLE
import org.opensim.modeling.*
table = TimeSeriesTable();

% Define Column Names (OpenSim format)
colNames = {
    'pelvis_tilt', 'pelvis_list', 'pelvis_rotation', ...
    'pelvis_tx', 'pelvis_ty', 'pelvis_tz', ...
    'hip_flexion_r', 'hip_adduction_r', 'hip_rotation_r', ...
    'knee_angle_r', 'ankle_angle_r', ...
    'hip_flexion_l', 'hip_adduction_l', 'hip_rotation_l', ...
    'knee_angle_l', 'ankle_angle_l', ...
    'lumbar_extension', 'lumbar_bending', 'lumbar_rotation'
};

% Add Labels
labels = StdVectorString();
for i = 1:length(colNames)
    labels.add(colNames{i});
end
table.setColumnLabels(labels);

% Fill Data
rowVec = RowVector(length(colNames), 0);

for i = 1:nRows
    % 1. Set Pelvis Positions (Swapped & Offset)
    rowVec.set(3, raw_tx(i) + offsetX); % pelvis_tx
    rowVec.set(4, raw_ty(i) + offsetY); % pelvis_ty
    rowVec.set(5, raw_tz(i) + offsetZ); % pelvis_tz
    
    % 2. Set Pelvis Angles
    rowVec.set(0, trialData.pelvis_angle_tilt(i));
    rowVec.set(1, trialData.pelvis_angle_list(i));
    rowVec.set(2, trialData.pelvis_angle_rotation(i));
    
    % 3. Set Joint Angles
    rowVec.set(6, trialData.hip_angle_flexion_r(i));
    rowVec.set(7, trialData.hip_angle_adduction_r(i));
    rowVec.set(8, trialData.hip_angle_rotation_r(i));
    rowVec.set(9, trialData.knee_angle_flexion_r(i));
    rowVec.set(10, trialData.ankle_angle_flexion_r(i));
    
    rowVec.set(11, trialData.hip_angle_flexion_l(i));
    rowVec.set(12, trialData.hip_angle_adduction_l(i));
    rowVec.set(13, trialData.hip_angle_rotation_l(i));
    rowVec.set(14, trialData.knee_angle_flexion_l(i));
    rowVec.set(15, trialData.ankle_angle_flexion_l(i));
    
    rowVec.set(16, trialData.lumbar_angle_extension(i));
    rowVec.set(17, trialData.lumbar_angle_bending(i));
    rowVec.set(18, trialData.lumbar_angle_rotation(i));

    table.appendRow(time(i), rowVec);
end

% Metadata
if max(abs(trialData.knee_angle_flexion_r)) > 3.5
    table.addTableMetaDataString('inDegrees', 'yes');
else
    table.addTableMetaDataString('inDegrees', 'no');
end

%% 6. SAVE
outputFile = 'Subject01_Walk_Kinematics_final.sto';
STOFileAdapter.write(table, outputFile);
fprintf('Success! Created: %s\n', outputFile);