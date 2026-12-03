#!/usr/bin/env bash
set -eo pipefail
# Cada comando tendrá su propia sesión/grupo, independiente de esta terminal.
set +m

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    printf '%s\n' 'Uso: ./simulacion.sh [--explorar-aulas] [--referencia-odom]' \
        '     ./simulacion.sh --mapa-guardado DIRECTORIO' \
        'Inicia Gazebo, navegación, SLAM y RViz.' \
        '--explorar-aulas inicia además la exploración y el detector de aulas.' \
        '--referencia-odom monta el mapa con la pose exacta de Gazebo.' \
        '--mapa-guardado carga el mapa y las aulas con AMCL.' \
        'Ctrl+C cierra todos los procesos del lanzamiento.'
    exit 0
fi
explorar_aulas=false
referencia_odom=false
mapa_guardado=""
while (( $# )); do
    case "$1" in
        --explorar-aulas) explorar_aulas=true ;;
        --referencia-odom) referencia_odom=true ;;
        --mapa-guardado)
            if [[ -z "${2:-}" || "$2" == --* ]]; then
                printf 'Indica el directorio que contiene mapa.yaml y aulas.yaml.\n' >&2
                exit 2
            fi
            mapa_guardado="$2"
            shift
            ;;
        *)
            printf 'Opción desconocida. Consulta %s --help.\n' "$0" >&2
            exit 2
            ;;
    esac
    shift
done

if [[ -n "$mapa_guardado" ]] && { "$explorar_aulas" || "$referencia_odom"; }; then
    printf 'Elige exploración o localización con un mapa guardado.\n' >&2
    exit 2
fi

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
for archivo in /opt/ros/foxy/setup.bash /usr/share/gazebo/setup.bash \
               "$WS/install/setup.bash" "$WS/config/rviz_config.rviz"; do
    if [[ ! -f "$archivo" ]]; then
        printf 'No existe %s. Ejecuta el script en el entorno Foxy con el workspace compilado.\n' "$archivo" >&2
        exit 1
    fi
done
command -v setsid >/dev/null || { printf 'Falta setsid (paquete util-linux).\n' >&2; exit 1; }
if [[ -z "${DISPLAY:-}" ]]; then
    printf 'Falta DISPLAY para abrir Gazebo y RViz.\n' >&2
    exit 1
fi

# Cargar los mismos entornos que en los comandos manuales. Foxy no admite set -u.
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
# shellcheck disable=SC1091
source /usr/share/gazebo/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
cd -- "$WS" || exit 1
NAV_CONFIG="$(ros2 pkg prefix rosbot_description)/share/rosbot_description/config"
NAV_PARAMS="$NAV_CONFIG/nav2_params_sim.yaml"
if [[ -n "$mapa_guardado" ]]; then
    if [[ ! -f "$mapa_guardado/mapa.yaml" || ! -f "$mapa_guardado/mapa.pgm" ||
          ! -f "$mapa_guardado/aulas.yaml" ]]; then
        printf 'Faltan archivos del mapa o de las aulas en %s.\n' "$mapa_guardado" >&2
        exit 1
    fi
    mapa_guardado="$(cd -- "$mapa_guardado" && pwd)"
    NAV_PARAMS="$NAV_CONFIG/nav2_params_nav_amcl_sim_demo.yaml"
fi
if [[ ! -f "$NAV_PARAMS" ]]; then
    printf 'No existe el perfil de navegación: %s\n' "$NAV_PARAMS" >&2
    exit 1
fi

camara=true
if "$explorar_aulas" || [[ -n "$mapa_guardado" ]]; then
    ros2 pkg prefix rosbot_exploration >/dev/null
    camara=false
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}"
    export ROS_LOCALHOST_ONLY=1
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
    if [[ "$RMW_IMPLEMENTATION" == rmw_cyclonedds_cpp && -z "${CYCLONEDDS_URI:-}" ]]; then
        export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>80</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
    fi
    printf 'Mapa y aulas en el dominio ROS %s.\n' "$ROS_DOMAIN_ID"
fi

pids=()
nombres=()

# Invocada desde el manejador de EXIT.
# shellcheck disable=SC2317
hay_procesos() {
    local pid
    for pid in "${pids[@]}"; do
        if kill -0 -- "-$pid" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

# shellcheck disable=SC2317
cerrar() {
    local resultado=$? i pid limite senal
    trap - EXIT
    trap '' INT TERM
    if (( ${#pids[@]} == 0 )); then
        exit "$resultado"
    fi
    printf '\nCerrando la simulación...\n'

    for i in "${!pids[@]}"; do
        pid="${pids[$i]}"
        # ros2 launch propaga SIGINT a sus nodos. Evitar enviársela dos veces.
        # ros2 run espera que la terminal también interrumpa a su ejecutable.
        if [[ "${nombres[$i]}" != RViz ]] && kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
        else
            kill -INT -- "-$pid" 2>/dev/null || true
        fi
    done

    limite=$((SECONDS + 12))
    while hay_procesos && (( SECONDS < limite )); do
        sleep 0.2
    done
    # Si un nodo se bloquea, terminar únicamente los grupos de este script.
    for senal in TERM KILL; do
        hay_procesos || break
        for pid in "${pids[@]}"; do
            kill -"$senal" -- "-$pid" 2>/dev/null || true
        done
        if [[ "$senal" == TERM ]]; then
            limite=$((SECONDS + 5))
            while hay_procesos && (( SECONDS < limite )); do
                sleep 0.2
            done
        fi
    done
    for pid in "${pids[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
    printf 'Simulación detenida.\n'
    exit "$resultado"
}

trap cerrar EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

arrancar() {
    local nombre="$1"
    shift
    printf '\nIniciando %s...\n' "$nombre"
    # Background commands inherit SIGINT ignored from Bash without job control.
    setsid python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' "$@" &
    pids+=("$!")
    nombres+=("$nombre")
}

arrancar Gazebo ros2 launch rosbot_description rosbot_sim.launch.py \
    use_sim_time:=true gui:=true "camera:=$camara"
arrancar Navegación ros2 launch rosbot_description rosbot_navigation_sim.launch.py \
    use_sim_time:=true "params:=$NAV_PARAMS"
if [[ -n "$mapa_guardado" ]]; then
    arrancar Localización ros2 launch nav2_bringup localization_launch.py \
        use_sim_time:=true "map:=$mapa_guardado/mapa.yaml" "params_file:=$NAV_PARAMS"
    arrancar Aulas python3 -B -u scripts/aulas_automaticas.py --ros-args \
        -p use_sim_time:=true -p "catalogo:=$mapa_guardado/aulas.yaml"
    printf '\nFija la pose real de arranque con 2D Pose Estimate en RViz.\n'
else
    arrancar SLAM ros2 launch rosbot_description slam_toolbox_sim.launch.py \
        "referencia_odom:=$referencia_odom"
fi
arrancar RViz ros2 run rviz2 rviz2 -d config/rviz_config.rviz \
    --ros-args -p use_sim_time:=true

if "$explorar_aulas"; then
    arrancar Detector python3 -B -u scripts/aulas_automaticas.py --ros-args -p use_sim_time:=true
    arrancar Exploración ros2 launch rosbot_exploration exploration.launch.py \
        use_sim_time:=true autostart:=true visitar_aulas:=true
fi

printf '\nPulsa Ctrl+C para cerrar la simulación.\n'
resultado=0
wait -n "${pids[@]}" || resultado=$?
printf '\nUno de los comandos ha terminado (código %s); se cierra el resto.\n' "$resultado"
exit "$resultado"
