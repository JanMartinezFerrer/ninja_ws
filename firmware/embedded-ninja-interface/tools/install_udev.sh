#!/usr/bin/env bash
# Crea un symlink fijo /dev/<nombre> para cada placa, por número de serie:
#   teensy_ninja  Teensy de la base (solo para depurar por USB, normalmente va por la ESP)
#   esp_master    AtomS3R conectada al PC
#   esp_robot     ESP32-S3 N16R8 de la base (solo para grabarla), por su USB nativo
# Uso: conectar SOLO esa placa y ejecutar
#   ./tools/install_udev.sh esp_master            # autodetecta el puerto
#   ./tools/install_udev.sh esp_robot /dev/ttyACM1
# Con las dos ESP conectadas, pasa el puerto y comprueba la MAC que imprime (link_config.h).
# En las ESP32-S3 el número de serie USB es su MAC: el script la imprime lista para link_config.h.
set -euo pipefail

NAME=${1:-}
case $NAME in
  teensy_ninja)          VID=16c0 ;;
  esp_master|esp_robot)  VID=303a ;;
  *) echo "Uso: $0 <teensy_ninja|esp_master|esp_robot> [puerto]" >&2; exit 1 ;;
esac
RULE=/etc/udev/rules.d/99-${NAME//_/-}.rules

dev=${2:-}
if [[ -z $dev ]]; then
  mapfile -t found < <(for d in /dev/ttyACM*; do
    [[ -e $d ]] && udevadm info -q property -n "$d" | grep -q "^ID_VENDOR_ID=$VID$" && echo "$d"
  done)
  if (( ${#found[@]} != 1 )); then
    echo "Placas $VID encontradas: ${#found[@]} (${found[*]:-ninguna}). Conecta solo una o pasa el puerto." >&2
    exit 1
  fi
  dev=${found[0]}
fi

serial=$(udevadm info -q property -n "$dev" | sed -n 's/^ID_SERIAL_SHORT=//p')
[[ -n $serial ]] || { echo "No se pudo leer el número de serie de $dev" >&2; exit 1; }

echo "Puerto $dev, serie $serial -> /dev/$NAME"
echo "SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"$VID\", ATTRS{serial}==\"$serial\", SYMLINK+=\"$NAME\", MODE=\"0666\"" \
  | sudo tee "$RULE"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
sleep 1
ls -l "/dev/$NAME"

if [[ $VID == 303a ]]; then
  mac=$(echo "$serial" | tr -d ':' | sed 's/../0x&, /g; s/, $//')
  const=$([[ $NAME == esp_master ]] && echo MAC_MASTER || echo MAC_ROBOT)
  echo
  echo "Para include/link_config.h:"
  echo "constexpr uint8_t ${const}[6] = { ${mac^^} };" | sed 's/0X/0x/g'
fi
