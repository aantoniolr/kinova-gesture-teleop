# Estado de la mano, tal como lo publica hand_perception (desde el host, por rosbridge).
# Es igual para todos los sensores (Kinect, webcam, Leap).
#
# Frame común de la mano (lo arma cada sensor):
#   x = hacia la derecha del usuario
#   y = hacia arriba
#   z = hacia adelante (alejándose del cuerpo del usuario, "ir a agarrar")
# Solo importan los desplazamientos: la referencia se toma al enganchar el control.

float64 stamp        # hora de captura en el host (segundos). Solo informativo.
bool hand_present    # ¿se ve una mano?
float32 x            # posición de la palma [m]
float32 y            # [m]
float32 z            # [m] (no válido si has_depth es false)
bool has_depth       # false con webcam: z no se usa
float32 pinch        # 0 = pulgar e índice separados, 1 = tocándose
float32 fist         # 0 = mano abierta, 1 = puño cerrado
float32 peace        # 0..1 gesto de la paz (índice y medio estirados) -> volver a home
float32 ok           # 0..1 OK de canto (pulgar e índice en círculo, mano de perfil) -> girar la muñeca
float32 circle       # 0..1 pulgar e índice en círculo, criterio laxo (para mantener el OK al girar)
float32 roll         # [rad] inclinación de la mano: 0 = vertical, + = girada hacia la derecha del usuario
