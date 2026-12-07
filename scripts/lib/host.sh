# One-time setup of the host itself (things a container cannot do).

# Install the udev rules in hardware/udev/ (stable /dev/amr_base and /dev/rplidar names, RealSense USB access)
# and let the user open serial ports without sudo.
install_udev_rules() {
  local rules_changed=false rule installed

  # 99-esp32.rules became 99-amr-base.rules: drop the old copy, or it keeps creating /dev/esp32.
  if grep -qs 'SYMLINK+="esp32"' /etc/udev/rules.d/99-esp32.rules; then
    info "Removing the old 99-esp32.rules..."
    sudo rm -f /etc/udev/rules.d/99-esp32.rules || return 1
    rules_changed=true
  fi

  for rule in "$REPO_ROOT"/hardware/udev/*.rules; do
    installed="/etc/udev/rules.d/$(basename "$rule")"
    if ! cmp -s "$rule" "$installed"; then
      info "Installing $(basename "$rule")..."
      sudo cp "$rule" "$installed" || return 1
      rules_changed=true
    fi
  done

  if $rules_changed; then
    sudo udevadm control --reload || return 1
    sudo udevadm trigger || return 1
  fi

  if getent group dialout >/dev/null && ! id -nG "$USER" | grep -qw dialout; then
    sudo usermod -aG dialout "$USER" || return 1
    echo "Added $USER to the 'dialout' group. Log out and back in for it to apply."
  fi
}
