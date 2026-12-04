# One-time setup of the host itself (things a container cannot do).

# Install the udev rules in hardware/udev/ (stable /dev/esp32 and /dev/rplidar names, RealSense USB access)
# and let the user open serial ports without sudo.
install_udev_rules() {
  local rules_changed=false rule installed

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
