%% STEP 7: EMERGENCY DATA REPAIR (Fixed Logic)
clear; clc;
import org.opensim.modeling.*;

% 1. Load the Smoothed File
inputFile = 'Subject01_Walk_SMOOTHED.sto';
fprintf('Loading %s...\n', inputFile);
try
    table = TimeSeriesTable(inputFile);
catch
    error('File not found! Run Step 6 first.');
end

% 2. SCAN FOR BAD NUMBERS (Row-by-Row Method)
fprintf('Scanning for corrupted data...\n');
nRows = table.getNumRows();
nCols = table.getNumColumns();
badCount = 0;

for i = 0:nRows-1
    % Get the Row Vector (Safe Method)
    row = table.getRowAtIndex(i);
    
    for j = 0:nCols-1
        % Check Value
        val = row.get(j); 
        
        % If NaN (Not a Number) or Inf (Infinity)
        if isnan(val) || isinf(val)
            row.set(j, 0.0); % Replace with 0
            badCount = badCount + 1;
        end
    end
end

fprintf('Found and repaired %d corrupted values.\n', badCount);

% 3. SAVE AS "REPAIRED"
outputFile = 'Subject01_Walk_REPAIRED.sto';
STOFileAdapter.write(table, outputFile);
fprintf('SUCCESS! Created: %s\n', outputFile);