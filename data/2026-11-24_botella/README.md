# Ensayo: coger una botella (24/11/2026)

Teleoperación por gestos con el Kinova MICO² real (`m1n6s300`), unos 564 s.

| Archivo | Contenido |
|---|---|
| `prueba_botella.csv` | Columnas `t,x,y,z,vx,vy,vz,f1,f2,f3,j2,j3,j5,fx,fy,fz`: pose de la pinza (m), velocidad comandada (m/s), posición de los 3 dedos, ángulos articulares 2/3/5 y fuerza en la herramienta. Rango de la pinza: x 0,18–0,52, y −0,35–0,01, z 0,07–0,49 m. |
| `wrench.csv` | Fuerza/par en la herramienta (`rostopic echo -p`). |
| `torques.csv` | Pares articulares (`rostopic echo -p`). |

El `.bag` original (6,3 MB, topics: finger_position, joint_angles, joint_torques, tool_wrench, cmd_vel, gripper_closed, hand_state, tool_pose, teleop_state, rosout) no se incluye en el repositorio por tamaño.
