clc, clear, close all;
%% Quadcopter path simulation
%

% Load data of Quadcopter and its controller gains, and waypoint test
load("DJI_Mavic_2_Pro.mat");
load("paramController1.mat");
load("Test1_point2point_Waypoints.mat");
% Choose - Path calculation
typeOfPath = {"point2point","interpolation","linear"};

% Constructors
NumberOfDrones=5;
planner=MultiDronePlanner(NumberOfDrones,waypointsMatrix,"circ",1);
planner.generatePaths();
paths=planner.getPaths();

for i=1:NumberOfDrones
    drones_params=DJI_Mavic_2_Pro;
    xO=paths{i}(1,:).';
    xB=zeros(6,1);
    drones_params.xInit={xO,xB};
    drone{i}=Quadcopter(drones_params);
    controller{i}=ControllerPID(paramCntrl);
    path{i}=Path(paths{i});
end


% drone = Quadcopter(DJI_Mavic_2_Pro);
% controller = ControllerPID(paramCntrl);
% path = Path(waypointsMatrix);

% Options of simulation
Animation = true;

% time and data parameters
dt = 0.01; % Step time
timeStart = 0; timeEnd = 30;
nPoints = (timeEnd-timeStart)/dt + 1;

% Path calculation
selection = typeOfPath{3};
switch selection
    case "point2point"
    case "interpolation"
        numberOfPoints = 2; % 4 by default
        for i=1:NumberOfDrones
            path{i}.InterpolationTrayectory(numberOfPoints);
        end
    case "linear"
        for i=1:NumberOfDrones
            path{i}.LinearTrajectory([dt, nPoints], 0.8);
            path{i}.distanceTolerance = 0.8;
        end
        LastDistanceTolerance = 0.01;
end

% Limits of 3D scenario
Limits_X = [-1,7]; Limits_Y = [-1,4]; Limits_Z = [-1 4];

% Data of simulation
data.t = linspace(timeStart,timeEnd,nPoints);
for i=1:NumberOfDrones
    data.x{i} = zeros(nPoints,drone{i}.numberOfStates);
    data.Inputs{i} = zeros(nPoints,drone{i}.numberOfInputs);
    data.Reference{i} = path{i}.trajectory;
    data.distance{i} = zeros(nPoints,1);
end
data.breakTime = timeEnd; data.breakIndex = nPoints;


%% **************************************************************************************
% Simulation
%***************************************************************************************
for j=1:NumberOfDrones
    data.x{j}(1,:) = [drone{j}.xO; drone{j}.xB];
    data.Rotational{j}(:,:,1) = drone{j}.RotationalMatrix;
    for i=2:nPoints
        % Normal operation
        if(~path{j}.goalAchieved)
            % Motor thrust calculation
            if(strcmp(path{j}.distributionOfPoints,"Discrete"))
                motorThrust = controller{j}.Compute(dt,data.x{j}(i-1,:),data.Reference{j}(path{j}.actualPoint,:),drone{j});
            else
                motorThrust = controller{j}.Compute(dt,data.x{j}(i-1,:),data.Reference{j}(i,:),drone{j});
            end
        
            % Quadcopter model, update states and record data
            data.x{j}(i,:) = drone{j}.Update(dt,motorThrust);
            data.Inputs{j}(i,:) = motorThrust;
    
            % Distance between Drone to waypoints
            data.distance{j}(i) = path{j}.distance2Waypoint(data.x{j}(i,1:3));
            % Final continuous trajectory point
            if(strcmp(path{j}.distributionOfPoints,"Continuous") && path{j}.actualPoint == (path{j}.numberOfPoints))
                path{j}.distanceTolerance = LastDistanceTolerance;
            end
            % Reach waypoints
            if((data.distance{j}(i) < path{j}.distanceTolerance))
                path{j}.UpdatePoint;
                if(path{j}.goalAchieved)
                    data.breakTime = data.t;
                    data.breakIndex = i;
                end
            end
            % Break the computes
            else
                data.x{j}(i,:) = data.x{j}(i-1,:);
                data.Inputs{j}(i,:) = data.Inputs{j}(i-1,:);
                data.distance{j}(i) = data.distance{j}(i-1);
        end
    end
end


%***************************************************************************************
% Scenario graph
%***************************************************************************************    
PathSims = figure; PathSims.Name = "Quadcopter path simulation";
PathSims.Visible = 'on';

% 3D animation scenario
view(3); % Line for 3D point of view.

for i=1:NumberOfDrones
    subplot(2,2,1);
    markerPath = "none";
    if(strcmp(path{i}.distributionOfPoints,"Discrete"))
        markerPath = "o";
    end
    plot3(data.Reference{i}(:,1),data.Reference{i}(:,2),data.Reference{i}(:,3),...
          "Color",'c',"Marker",markerPath,"MarkerFaceColor","auto","LineStyle","--"); grid minor, hold on;
    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
    ax.XLim = Limits_X; ax.YLim = Limits_Y; ax.ZLim = Limits_Z;
    xlabel('$x$ [m]','interpreter','latex','FontSize',14);
    ylabel('$y$ [m]','interpreter','latex','FontSize',14);
    zlabel('$z$ [m]','interpreter','latex','FontSize',14);
    
    % Inputs: Motor Thrust
    subplot(2,2,3);
    plot(data.t,data.Inputs{i}(:,1),"DisplayName","Motor 1"); grid minor, hold on;
    plot(data.t,data.Inputs{i}(:,2),"DisplayName","Motor 2");
    plot(data.t,data.Inputs{i}(:,3),"DisplayName","Motor 3");
    plot(data.t,data.Inputs{i}(:,4),"DisplayName","Motor 4");

    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
    xlabel('$t$ [s]','interpreter','latex','FontSize',20);
    ylabel('Force [N]','interpreter','latex','FontSize',20);
    legend("Interpreter","latex",'FontSize',12);
    
    % Space state
    subplot(4,2,2), plot(data.t,data.x{i}(:,1)); grid minor, hold on;
                    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
                    ax.YLim = Limits_X;
                    ylabel('$x(t)$ [m]','interpreter','latex','FontSize',20);
    subplot(4,2,4), plot(data.t,data.x{i}(:,2)); grid minor, hold on;
                    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
                    ax.YLim = Limits_Y;
                    ylabel('$y(t)$ [m]','interpreter','latex','FontSize',20);
    subplot(4,2,6), plot(data.t,data.x{i}(:,3)); grid minor, hold on;
                    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
                    ax.YLim = Limits_Z;
                    ylabel('$z(t)$ [m]','interpreter','latex','FontSize',20);
    
    % Angle state
    subplot(4,2,8);
    plot(data.t,data.x{i}(:,4),'DisplayName',"Roll"); grid minor, hold on;
    plot(data.t,data.x{i}(:,5),'DisplayName',"Pitch");
    plot(data.t,data.x{i}(:,6),'DisplayName',"Yaw");
    ax = gca; ax.FontSize = 14; ax.TickLabelInterpreter = "latex";
    xlabel('$t$ [s]','interpreter','latex','FontSize',20);
    ylabel('$\angle (t)$ [rad]','interpreter','latex','FontSize',20);
    legend("Interpreter","latex");

end


%% **************************************************************************************
% Animation
%***************************************************************************************
subplot(2,2,1);
if(Animation)
     for i=1:NumberOfDrones
        % Animation
        pauseTime = 0.001;
        % Body-frame {B} axis 3D-object
        BodyFrame{i} = patch;
        BodyFrame{i}.Vertices = 0.3*[0,0,0; 1,0,0; 0,1,0; 0,0,1];
        BodyFrame{i}.Faces = [2,1; 3,1; 4,1];
        BodyFrame{i}.EdgeColor = 'flat';
        BodyFrame{i}.FaceVertexCData = [0,0,0; 1,0,0; 0,1,0; 0,0,1];
        BodyFrame{i}.LineWidth = 2;
    
        % Quadcopter
        droneModel{i} = patch;
        droneModel{i}.Vertices = drone{i}.L*[1,0,0; -1,0,0; 0,1,0; 0,-1,0];
        droneModel{i}.Faces = [1,2; 3,4];
        droneModel{i}.EdgeColor = 'flat';
        droneModel{i}.FaceVertexCData = [0,0,0; 0,0,0; 0,0,0; 0,0,0];
        droneModel{i}.LineWidth = 2;
     
        % Axis for animation
        h{i} = hgtransform;
        set(BodyFrame{i},"Parent",h{i}); set(droneModel{i},"Parent",h{i});
     end 

        % Frames
     data_frame = 10; % data per frame
     frames = (length(data.t)-1)/data_frame; % number of frames
     counterFrame = 0;
        for j = 1:max(data.breakIndex)
            
            if (mod(j,data_frame)==0)
                counterFrame=counterFrame+1;
            end

            for i=1:NumberOfDrones
                Rotation = makehgtform("xrotate",data.x{i}(j,4))*makehgtform("yrotate",data.x{i}(j,5))...
                    *makehgtform("zrotate",data.x{i}(j,6));
                Position = makehgtform("translate",data.x{i}(j,1:3));
                h{i}.Matrix = Position*Rotation;
                title(strcat("Time simulation: ",num2str(dt*(j-1),'%3.3f')));
%% Error on the title, becouse it takes the max one, or puts all together

                % Curve of the moving object
                if(mod(j,data_frame) == 0)
                    %counterFrame = counterFrame + 1;
                    index_initial = (counterFrame-1)*data_frame + 1;
                    index_ending = (counterFrame*data_frame) + 1;
                    if index_ending <= length(data.x{i})
                    plot3(data.x{i}(index_initial:index_ending,1),data.x{i}(index_initial:index_ending,2),...
                        data.x{i}(index_initial:index_ending,3),"Color",[1 0.5 0],"LineStyle","-","LineWidth",1.5);
                    end
                end
            end
            % Pause of frame
            pause(pauseTime);
        end
    
else
    % Without animation
    for i=1:NumberOfDrones
    plot3(data.x{i}(:,1),data.x{i}(:,2),data.x{i}(:,3),"Color","y","LineStyle","-","LineWidth",1.5);
    end
    tiempo_total = max(data.breakTime);
    title(sprintf("Time simulation: %.3fs", tiempo_total));
    %% Error on the title, becouse it takes the max one, or puts all together
end


    

