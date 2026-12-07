#!/usr/bin/env bash

# Exit on unexpected script errors
set -e

echo "===================================================="
echo "      🔮 INTERACTIVE USB DEVLINK GENERATOR"
echo "===================================================="

sudo usermod -a -G dialout $USER

# 1. Gather all USB devices with readable indexes
echo "Scanning USB bus..."
mapfile -t USB_DEVICES < <(lsusb | grep -v "root hub")

if [ ${#USB_DEVICES[@]} -eq 0 ]; then
    echo "❌ No external USB devices found. Is your device attached to WSL?"
    exit 1
fi

# 2. Present interactive selection menu
echo -e "\nSelect the target USB device:"
echo "----------------------------------------------------"
for i in "${!USB_DEVICES[@]}"; do
    echo "  [$((i+1))] ${USB_DEVICES[$i]}"
done
echo "----------------------------------------------------"

while true; do
    read -rp "Enter choice (1-${#USB_DEVICES[@]}): " CHOICE
    if [[ "$CHOICE" =~ ^[0-9]+$ ]] && [ "$CHOICE" -ge 1 ] && [ "$CHOICE" -le "${#USB_DEVICES[@]}" ]; then
        SELECTED_DEVICE="${USB_DEVICES[$((CHOICE-1))]}"
        break
    else
        echo "Invalid choice. Please pick a number from the menu."
    fi
done

echo -e "\nYou selected: $SELECTED_DEVICE"

# 3. Parse selected device IDs
VID_PID=$(echo "$SELECTED_DEVICE" | awk '{print $6}')
VID=$(echo "$VID_PID" | cut -d':' -f1)
PID=$(echo "$VID_PID" | cut -d':' -f2)

# 4. Prompt for custom device symlink name
echo -e "\n===================================================="
echo " STEP 2: Choose Target Symlink Name"
echo "===================================================="
read -rp "Enter desired dev name (e.g., u2can, my_motor, robot_arm): " CUSTOM_NAME

# Sanitize input (remove slashes or spaces)
CUSTOM_NAME=$(echo "$CUSTOM_NAME" | tr -cd '[:alnum:]_-')

if [ -z "$CUSTOM_NAME" ]; then
    echo "Defaulting to 'u2can_device' due to empty/invalid string."
    CUSTOM_NAME="u2can_device"
fi

TARGET_LINK="/dev/$CUSTOM_NAME"
echo "Your device will be linked at: $TARGET_LINK"

# 5. Generate and write the custom udev Rule
echo -e "\n===================================================="
echo " STEP 3: Writing Configuration Rules"
echo "===================================================="
RULE_FILE="/etc/udev/rules.d/99-interactive-usb.rules"
RULE_CONTENT="SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"$VID\", ATTRS{idProduct}==\"$PID\", MODE=\"0666\", SYMLINK+=\"$CUSTOM_NAME\""

echo "Writing rule to $RULE_FILE..."
echo "$RULE_CONTENT" | sudo tee "$RULE_FILE" > /dev/null

# 6. Reload the hardware management engine
echo -e "\n===================================================="
echo " STEP 4: Reloading Systems Engine"
echo "===================================================="
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "udev rule matrix refreshed successfully!"

# 7. Check for dynamic device assignment status
echo -e "\n===================================================="
echo " STEP 5: Validating Hardware Mapping Engine"
echo "===================================================="
# Scan for an active device matching the IDs to extract the current tty path
TTY_MATCH=$(udevadm trigger --verbose --dry-run --subsystem-match=tty --attr-match=idVendor="$VID" --attr-match=idProduct="$PID" 2>/dev/null | head -n 1 || true)

if [ -n "$TTY_MATCH" ]; then
    NODE_NAME=$(basename "$TTY_MATCH")
    echo "System assigned hardware node: /dev/$NODE_NAME"
    echo "----------------------------------------------------"
    sudo udevadm info --query=property --name="/dev/$NODE_NAME" | grep -E "ID_VENDOR_ID|ID_MODEL_ID|DEVNAME|DEVLINKS"
    echo "----------------------------------------------------"
else
    echo "ℹ️ Device successfully registered in rule matrix."
    echo "If using WSL2, remember to detach and re-attach via Windows 'usbipd' to fully bind the custom link."
fi
echo "===================================================="
