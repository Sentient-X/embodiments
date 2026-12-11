#!/bin/bash
# Install exactly what a host-packages.txt pins for this computer's Ubuntu release and
# architecture, from the sources it names, and hold them. The format is
# sx_embodiment_drivers::host_packages; the station's host apply installs the same pins on a
# robot host. This is for a build or a throwaway container, run as root:
#
#   install-host-packages.sh <host-packages.txt> run     # what a host runs
#   install-host-packages.sh <host-packages.txt> build   # also what a build compiles against
#
# It refuses a release or architecture the declaration has no pin for (nothing untested is
# installed), and prints each package's installed version as `package=version` at the end.
set -euo pipefail
declaration=${1:?usage: install-host-packages.sh <host-packages.txt> run|build}
use=${2:?usage: install-host-packages.sh <host-packages.txt> run|build}
[[ "$use" == run || "$use" == build ]] || { echo "use is run or build, not $use" >&2; exit 2; }
directory=$(cd "$(dirname "$declaration")" && pwd)
series=$(. /etc/os-release && echo "$VERSION_CODENAME")
arch=$(dpkg --print-architecture)
export DEBIAN_FRONTEND=noninteractive

declare -A uri component fingerprint
pins=()
packages=()
vendors=()
while read -r first second third fourth fifth rest; do
  [[ -z "$first" || "$first" == \#* ]] && continue
  if [[ "$first" == source ]]; then
    uri[$second]=$third component[$second]=$fourth fingerprint[$second]=$fifth
    continue
  fi
  [[ "$first" == "$series" && "$second" == "$arch" ]] || continue
  [[ "$third" == run || "$use" == build ]] || continue
  pin=${fifth%%#*}
  pins+=("$pin")
  packages+=("${pin%%=*}")
  [[ "$fourth" == ubuntu || " ${vendors[*]} " == *" $fourth "* ]] || vendors+=("$fourth")
done < <(sed 's/#.*//' "$declaration")
if [[ ${#pins[@]} -eq 0 ]]; then
  echo "$declaration pins nothing for $series/$arch: refusing an untested version" >&2
  exit 1
fi

if [[ ${#vendors[@]} -gt 0 ]]; then
  # A vendor repository is https and its key is checked with gpg; a bare image has neither.
  if ! command -v gpg >/dev/null || [[ ! -e /etc/ssl/certs/ca-certificates.crt ]]; then
    apt-get update -qq >/dev/null
    apt-get install -y -qq --no-install-recommends ca-certificates gnupg >/dev/null
  fi
  mkdir -p /etc/apt/keyrings
  for name in "${vendors[@]}"; do
    key="$directory/$name.asc"
    # The key beside the declaration must be the one it names, before apt trusts it.
    found=$(gpg --show-keys --with-colons "$key" | awk -F: '$1 == "fpr" { print $10; exit }')
    if [[ "$found" != "${fingerprint[$name]}" ]]; then
      echo "$key is $found, not ${fingerprint[$name]}" >&2
      exit 1
    fi
    ours="/etc/apt/sources.list.d/sx-$name.list"
    # A second entry for the same URI with another signed-by makes apt refuse every command:
    # a source the host already names is used as it is.
    named=$(grep -rlsF -- "${uri[$name]}" /etc/apt/sources.list /etc/apt/sources.list.d || true)
    if [[ -n "$(grep -vxF "$ours" <<<"$named" || true)" ]]; then
      rm -f "$ours"
      continue
    fi
    install -m 0644 "$key" "/etc/apt/keyrings/sx-$name.asc"
    echo "deb [signed-by=/etc/apt/keyrings/sx-$name.asc] ${uri[$name]} $series ${component[$name]}" \
      > "$ours"
  done
fi
apt-get update -qq >/dev/null
apt-get install -y -qq --no-install-recommends --allow-downgrades --allow-change-held-packages \
  "${pins[@]}" >/dev/null
apt-mark hold "${packages[@]}" >/dev/null
dpkg-query -W -f='${Package}=${Version}\n' "${packages[@]}"
