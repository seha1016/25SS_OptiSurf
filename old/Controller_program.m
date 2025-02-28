%% Clear communication
clear all;

mode_data_collection = 2; % 0=Fixed Data (for Test); 1=Arduino/IMU; 2=Smartphone 
mode_visualization = 2; % 0 = no visualisation; 1 = 3D-Diagram; 2 = Line Graph
mode_data_sending = 1; % 0 = no data is send to motor controller; 1 = send Data to control arduino
mode_use_orientation = 1; % Use orientation instead of acc and gyr (Smartphone only)

%Angle limit of the simulator (in degrees)
angle_limit_deg = 13;
% Time interval between measurements
dt = 0.1;
% Kalman filter variable (how strong should the Orientation of the
% smartphone be weighted?)
complement_alpha = 1;

%% Communikation with Motorcontroller
if(mode_data_sending)
    % Create Serial object. change "COM9" to correct COM-Port
    serialObj = serialport('COM5', 115200);
    disp("Verbindung mit Motorcontroller erfolgreich")
    % Configure Serial communication
    configureTerminator(serialObj,"CR/LF");
    flush(serialObj);
end

%% Init Connection to data source

if(mode_data_collection == 0) % Raw Data to test Algorithm
    % General Input that doesn't change
    a_temp = [0,0,9];
    g_temp = [0.1,0,0.1];
    % offset of IMU
    a_offset = [0, 0, 0];
    g_offset = [0, 0, 0];
    % proportional factor
    a_proportion = [1, 1, 1];
    g_proportion = [1, 1, 1];

elseif(mode_data_collection == 1) %Connect Arduino via USB
    % Support Package for Arduino Hardware is required
    while(true)
        try
            dev = arduino('COM10', 'MEGA2560', 'Libraries', 'I2C'); % Initiate Board
            imu = mpu6050(dev); %Initiate IMU
            comp_alpha = 0; % Set complementary factor to 0 because there is no such value from the IMU.
            disp("Connected to Arduino")
            break
        catch
            warning("Arduino can't be connected. Incorrect COM-Port or cable not plugged is")
            pause(0.5);
            continue
        end
    end
    % offset of IMU
    a_offset = [1.6694, -0.0944, 0];
    g_offset = [-0.014953, -0.012041, 0.0054025];
    % proportional factor
    a_proportion = [1, 1, 1];
    g_proportion = [1, 1, 1];
    disp("Arduino with IMU connected");

else % Connect Smartphone via Matlab app
    while(true)
        try
            clear dev;
            dev = mobiledev;
            pause(2)
            dev.AccelerationSensorEnabled;
            dev.AngularVelocitySensorEnabled;
            dev.OrientationSensorEnabled;
            if(dev.Orientation(1)<0) 
            orientation_z_offset = 360+dev.Orientation(1);
            else 
            orientation_z_offset = dev.Orientation(1);
            end
            break
            catch
            warning("Smartphone App is offline (Not open or smartphone is offline)")
            pause(0.5)
            continue
        end
    end
    % offset of IMU
    a_offset = [0, 0, 0];
    g_offset = [0, 0, 0];
    % proportional factor
    a_proportion = [1, 1, 1];
    g_proportion = [1, 1, 1];
    disp("Smartphone connected")
end

%% Get Orientation and visualize

angle_limit_rad = deg2rad(angle_limit_deg);

%IMU_Filter = imufilter(SampleRate=1/dt);
% Angle at start (Pitch, Roll, Yaw)
angle_rad_x = 0; angle_rad_y = 0; angle_rad_z = 0;
angle_rad_out = [0;0;0];

% Variables for mean filter of accelerometer data
angles_accel_timeline = zeros(5,2);
weigths= [1, 2, 3, 4, 5];
weigths = weigths/ sum(weigths);

% Init Graph for visualization
if(mode_visualization == 1)
    % Arrows
    arrows = [1 0 0; 0 1 0; 0 0 1];
    grid_borders = 2;
    % Setup of 3D-grid
    figure;
    %Axes
    axis equal;
    grid on;
    xlabel('X');
    xlim([-20,20])
    ylabel('Y');
    ylim([-20,20])
    zlabel('Z');
    zlim([-10,10])
    view(3);
elseif(mode_visualization == 2)
    figure
    subplot(2,1,1)
    angles_timeline = zeros(100,3);
    angles_limit = ones(100,1)*angle_limit_deg;
end

%time measurement (runtime control)
time_measurement = zeros(100,6);
n = 0;

while true
    %time measurement (start timer)
    n = n+1;
    tic

    % read Sensordata
    try
        if(mode_data_collection==1)
            a_temp = (readAcceleration(imu)-a_offset).*a_proportion;
            g_temp = (readAngularVelocity(imu)-g_offset).*g_proportion;
            orientation_temp = 0;
        elseif(mode_data_collection==2)
            a_temp = (dev.Acceleration-a_offset).*a_proportion;
            g_temp = (dev.AngularVelocity-g_offset).*g_proportion;
            eulersdeg1=dev.Orientation;
            orientation_temp = dev.Orientation;
        end
    catch
        warning("Error in connection with device")
    end

    if(isempty(a_temp)||isempty(g_temp))
        warning("No data of device (e.g. device at Standby)")
        pause(0.5)
        continue
    end

    %time measurement
    time_measurement(n,1)= toc;

   %Calculate Orientation with inbuild Matlab Object
   % angle_deg = eulerd(IMU_Filter(a_temp, g_temp),'XYZ','frame');
%%%%%%% % angle_deg =eulersdeg1
%%%%%%% % angle_rad = deg2rad(angle_deg);

   if(mode_data_collection == 2 && mode_use_orientation == 1)
       % Complementary Filter to use internal Orientation of Smartphone. 
        angle_deg(1) = (orientation_temp(3));
        angle_deg(2) = (orientation_temp(2));
       %angle_deg(3) = (orientation_temp(1));
        
       if(orientation_temp(1)<0)
           orientation_temp(1)=orientation_temp(1)+360;
       end
        orientation_temp(1)=orientation_temp(1)-orientation_z_offset;
        disp("Die Orientierung ist:")
        disp(orientation_temp(1))
        angle_deg(3) = orientation_temp(1)*(-1);%-orientation_z_offset);        
    end
    if(mode_data_collection == 2 && mode_use_orientation == 1)
        % Complementary Filter to use internal Orientation of Smartphone. 
        angle_rad(1) = deg2rad(orientation_temp(3)/15);
        angle_rad(2) = deg2rad(orientation_temp(2)/15);
        angle_rad(3) = deg2rad(orientation_temp(1)/15)*(-1);%-orientation_z_offset);
    end
 
    %angle_rad(3) = 0;
    % Limit x,y angles for output to Simulator
    angle_rad_out(1) = min(max(angle_rad(1), -angle_limit_rad), angle_limit_rad);
    angle_rad_out(2) = min(max(angle_rad(2), -angle_limit_rad), angle_limit_rad);
    angle_rad_out(3) = angle_rad(3);
 
    time_measurement(n,2)= toc-time_measurement(n,1);

    %Visualization
    if(mode_visualization == 1) % Show Data in 3D Matrix
        % Rotationsmatrix um die X-Achse (Roll)
        Rx = [1, 0, 0;
              0, cos(angle_rad(1)), -sin(angle_rad(1));
              0, sin(angle_rad(1)), cos(angle_rad(1))];

        % Rotationsmatrix um die Y-Achse (Pitch)
        Ry = [cos(angle_rad(2)), 0, sin(angle_rad(2));
              0, 1, 0;
              -sin(angle_rad(2)), 0, cos(angle_rad(2))];

        % Rotationsmatrix um die Z-Achse (Yaw)
        Rz = [cos(angle_rad(3)), -sin(angle_rad(3)), 0;
              sin(angle_rad(3)), cos(angle_rad(3)), 0;
              0, 0, 1];

        % Rotation Matrix combined
        R = Rz * Ry * Rx;
        rotatedArrows = (R * arrows')';

        % Show Data in Grid
        delete(gca)
        hold on;
        axis equal;
        grid on;
        xlabel('X');
        xlim([-grid_borders,grid_borders])
        ylabel('Y');
        ylim([-grid_borders,grid_borders])
        zlabel('Z');
        zlim([-grid_borders,grid_borders])
        view(3);
        quiver3(0, 0, 0, rotatedArrows(1, 1), rotatedArrows(1, 2), rotatedArrows(1, 3), 'r'); % X-Pfeil
        quiver3(0, 0, 0, rotatedArrows(2, 1), rotatedArrows(2, 2), rotatedArrows(2, 3), 'g'); % Y-Pfeil
        quiver3(0, 0, 0, rotatedArrows(3, 1), rotatedArrows(3, 2), rotatedArrows(3, 3), 'b'); % Z-Pfeil
        disp(rad2deg(angle_rad));

    elseif(mode_visualization == 2) % Draw line diagram
        angles_timeline = [angles_timeline(2:end,:); angle_deg];

        subplot(2,1,1)
        grid on;
        
        plot(angles_timeline(:,1:2));
        xlim([0,100]);
        ylim([-30,30]);
        title('Horizontal angle (x, y)');
        xlabel('Timestep (1s/10)')
        ylabel('Degree')
    
        subplot(2,1,2)
        grid on;
        plot(angles_timeline(:,3));
        xlim([0,100]);
        ylim([-180,180]);
        title('Rotation angle (z)');
        xlabel('Timestep (1s/10)')
        ylabel('Degree')
    end
    time_measurement(n,3)= toc-time_measurement(n,2);

    % Send data to arduino
    if(mode_data_sending) 
        % for trying: fixed values for all variables
        v = int16(1);
        kp = int16(1);
        kd = int16(1);
        t = int16(1);
        checkLetterStart = "a";
        checkLetterEnd = "z";

        angles_rad_int = int16(1000*angle_rad_out);
        DataToSend = [angles_rad_int(1), angles_rad_int(2), angles_rad_int(3), v, kp, kd, t];
        ArrayToSend = join(string(DataToSend), ',');
        
        % Nachricht als String verfassen
        StringToSend = strcat(checkLetterStart, ArrayToSend(1));
        for j = 2:length(ArrayToSend)
            StringToSend = strcat(StringToSend, ",", ArrayToSend(j));
        end
        StringToSend = strcat(StringToSend,checkLetterEnd);

        write(serialObj, StringToSend, "string");
        disp("Daten gesendet:")
        disp(StringToSend)

        flush(serialObj);
    end

    time_needed = toc; %End time of loop
    remainingTime = dt - time_needed; %Remaining time to wait to repeat interval
    if remainingTime > 0 % Are Calculations faster than interval?
        pause(remainingTime);
    else
        warning('Calculations take too much time. Please increase interval time.');
    end
    time_measurement(n,4)= toc-time_measurement(n,3);
end
