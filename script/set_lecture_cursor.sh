#!/usr/bin/env bash
# 강의 화면에서 마우스 커서가 잘 보이도록 밝은 노란색 커서(Bibata-Modern-Amber)로 바꾼다.
# Ubuntu GNOME 전용. 테마 설치에만 sudo 를 쓰고, 커서 설정은 사용자 계정에 저장하므로 sudo 없이 실행한다.
#
#   bash script/set_lecture_cursor.sh   # 실행 후 로그아웃 → 다시 로그인하면 적용된다
#
# ssh 로 실행해도 된다. 커서를 바꿀 사용자 계정으로 실행한다.
set -euo pipefail

THEME_NAME="Bibata-Modern-Amber"
VERSION="v2.0.7"
URL="https://github.com/ful1e5/Bibata_Cursor/releases/download/${VERSION}/${THEME_NAME}.tar.xz"
DEST_DIR="/usr/share/icons/${THEME_NAME}"

if [ "$(id -u)" -eq 0 ]; then
    echo "❌ sudo 없이 실행하세요. 커서 설정은 로그인한 사용자 계정에 저장됩니다."
    exit 1
fi

echo "1. ${THEME_NAME} (${VERSION}) 받기"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
curl -fsSL -o "$TMP/theme.tar.xz" "$URL"
tar -xJf "$TMP/theme.tar.xz" -C "$TMP"
[ -f "$TMP/$THEME_NAME/cursor.theme" ] || { echo "❌ 받은 파일에 ${THEME_NAME} 테마가 없습니다."; exit 1; }

echo "2. /usr/share/icons 에 설치하고 시스템 기본 커서로 지정"
sudo rm -rf "$DEST_DIR"
sudo cp -r "$TMP/$THEME_NAME" /usr/share/icons/
sudo update-alternatives --install /usr/share/icons/default/index.theme x-cursor-theme "$DEST_DIR/cursor.theme" 200
sudo update-alternatives --set x-cursor-theme "$DEST_DIR/cursor.theme"

echo "3. GNOME 커서 테마를 사용자 설정에 저장"
BUS="/run/user/$(id -u)/bus"
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] && [ -S "$BUS" ]; then
    export DBUS_SESSION_BUS_ADDRESS="unix:path=$BUS"   # ssh 로 들어와도 같은 사용자의 세션 버스를 쓴다
fi
if [ -n "${DBUS_SESSION_BUS_ADDRESS:-}" ]; then
    gsettings set org.gnome.desktop.interface cursor-theme "$THEME_NAME"
    SAVED=$(gsettings get org.gnome.desktop.interface cursor-theme)
else
    # 세션 버스가 없으면 임시로 띄워 ~/.config/dconf/user 에 저장한다. 다음 로그인 때 읽힌다.
    dbus-run-session -- gsettings set org.gnome.desktop.interface cursor-theme "$THEME_NAME"
    SAVED=$(dbus-run-session -- gsettings get org.gnome.desktop.interface cursor-theme)
fi
echo "   저장된 커서 테마: $SAVED"
[ "$SAVED" = "'$THEME_NAME'" ] || { echo "❌ 커서 테마가 저장되지 않았습니다."; exit 1; }

echo "✅ 완료. 로그아웃 후 다시 로그인하면 밝은 커서가 적용됩니다."
