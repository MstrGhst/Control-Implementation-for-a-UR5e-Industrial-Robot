%% Obtinerea robotului si parametriilor necesari
robotModel=loadrobot("universalUR5e",DataFormat='column');

homeConfig=homeConfiguration(robotModel);
massM=massMatrix(robotModel,homeConfig);
%% Proiectare controler PD

% Conditii impuse:
% Suprareglare de maxim 0.1%
% Durata Regim tranzitoriu de 5s
% Utilizam polinom caracteristic de ordin doi pentru calculul lui Kp si Kd 
% s^2 + 2*zeta*pulsatia*s + pulsatia^2

sigma=0.01; 
Tt=5;
zeta=sqrt((log(sigma)^2)/(pi^2+log(sigma)^2));
omegan=4/(zeta*Tt);
omegan=diag([omegan omegan omegan omegan omegan omegan]);

Kp=omegan.^2;
Kd=2*zeta*omegan;
%% Proiectare Controlul Impendantei in Spatiul Articulatiilor

load q0d.mat
sigma=0.01; 
Tt=5;
zeta=-sqrt((log(sigma)^2)/(pi^2+log(sigma)^2));
omegan=4/(zeta*Tt);
omegan=diag([omegan omegan omegan omegan omegan omegan]);

massM=massMatrix(robotModel,q0);

Kp=massM*(omegan.^2);
Kd=2*zeta*massM*omegan;

stiff=3.5;
Kp=stiff*Kp;
Kd=stiff*Kd;
