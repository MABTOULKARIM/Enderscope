#!/bin/bash
# Crée l'icône "EnderScope" sur le bureau du Raspberry Pi pour lancer l'IHM sans terminal.
# Utilisation (une seule fois) :  bash installer_icone.sh
DOSSIER="$(cd "$(dirname "$0")" && pwd)"          # dossier où se trouve IHM.py
BUREAU="$(xdg-user-dir DESKTOP 2>/dev/null)"
[ -d "$BUREAU" ] || BUREAU="$HOME/Desktop"
[ -d "$BUREAU" ] || BUREAU="$HOME/Bureau"
mkdir -p "$BUREAU" "$HOME/.local/share/applications"

if [ ! -f "$DOSSIER/IHM.py" ]; then
    echo "IHM.py introuvable dans $DOSSIER : lancez ce script depuis le dossier de l'IHM."
    exit 1
fi

ICONE="utilities-terminal"
for f in "$DOSSIER/icone.png" /usr/share/icons/hicolor/48x48/apps/camera-photo.png; do
    [ -f "$f" ] && ICONE="$f" && break
done

FICHIER="$BUREAU/EnderScope.desktop"
cat > "$FICHIER" <<FIN
[Desktop Entry]
Type=Application
Name=EnderScope
Comment=Lancer l'IHM du microscope EnderScope
Exec=bash -c 'cd "$DOSSIER" && python3 IHM.py >> ihm.log 2>&1'
Path=$DOSSIER
Icon=$ICONE
Terminal=false
Categories=Science;
FIN

chmod +x "$FICHIER"
cp "$FICHIER" "$HOME/.local/share/applications/EnderScope.desktop"
gio set "$FICHIER" metadata::trusted true 2>/dev/null

# Bureau du Raspberry Pi (pcmanfm) : lancer directement sans la question "Exécuter ?"
CONF="$HOME/.config/libfm/libfm.conf"
if [ -f "$CONF" ]; then
    if grep -q "^quick_exec=" "$CONF"; then
        sed -i 's/^quick_exec=.*/quick_exec=1/' "$CONF"
    else
        sed -i '/^\[config\]/a quick_exec=1' "$CONF"
    fi
fi

echo "Icône créée : $FICHIER"
echo "Elle est aussi dans le menu des applications. Le journal de l'IHM est dans $DOSSIER/ihm.log"
