#!/bin/sh
# Export the Pi 5's PWM0 channel 0 (GPIO12, physical pin 32) for the flag servo, and let the
# dashboard (user rover, group dialout) drive it. Run as root at boot by flag-pwm.service.
# Needs dtoverlay=pwm,pin=12,func=4 in /boot/firmware/config.txt (rover.sh flagsetup adds it).
# two 4-channel PWM blocks on the Pi 5: 1f00098000.pwm drives GPIO12 (the overlay), the other the fan
for c in $(for c in /sys/class/pwm/pwmchip*; do case $(readlink -f $c) in *98000.pwm*) echo "0 $c";; *) echo "1 $c";; esac; done | sort | cut -d' ' -f2); do
    [ "$(cat $c/npwm)" = 4 ] || continue          # the RP1 PWM block has 4 channels
    [ -d $c/pwm0 ] || { echo 0 > $c/export; sleep 0.5; }
    f="$c/pwm0/period $c/pwm0/duty_cycle $c/pwm0/enable"
    chgrp dialout $f && chmod g+w $f && echo "flag PWM ready: $c/pwm0" && exit 0
done
echo "no 4-channel PWM chip: is dtoverlay=pwm,pin=12,func=4 in /boot/firmware/config.txt (rebooted)?"
ls -l /sys/class/pwm
exit 1
