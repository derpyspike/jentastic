{
  lib,
  buildFHSEnv,
  platformio-core,
  pkgs,
}:

let
  pio-pkgs =
    pkgs:
    let
      inherit (platformio-core) python;
    in
    (with pkgs; [
      platformio-core
      zlib
      git
      xdg-user-dirs
      ncurses
      udev
      # Required for esp-idf and other frameworks that manage their own
      # Python virtual environments during the build process.
      # See: https://github.com/NixOS/nixpkgs/issues/133185
      cmake
      ninja
      uv
    ])
    ++ (with python.pkgs; [
      python
      setuptools
      pip
      wheel
      virtualenv
      bottle
    ]);

  # pioarduino publishes a "post" release that does not satisfy the espressif32
  # platform's `engines.platformio >=6.2.0` check (prerelease sorts below
  # 6.2.0). Pin the uv/pip penv to the exact core version, like upstream's
  # build container does.
  constraints = pkgs.writeText "platformio-constraints.txt" ''
    pioarduino==${platformio-core.version}
    platformio==${platformio-core.version}
  '';

in
buildFHSEnv {
  pname = "platformio";
  inherit (platformio-core) version;

  targetPkgs = pio-pkgs;
  # disabled temporarily because fastdiff no longer support 32bit
  # multiPkgs = pio-pkgs;

  meta = {
    description = "Open source ecosystem for IoT development";
    homepage = "https://platformio.org";
    maintainers = with lib.maintainers; [ mog ];
    license = lib.licenses.asl20;
    platforms = with lib.platforms; linux;
  };

  extraInstallCommands = ''
    ln -s $out/bin/platformio $out/bin/pio
    ln -s ${platformio-core.udev}/lib $out/lib
  '';

  # The espressif32 build shells out to idf_tools.py with the interpreter from
  # proc.get_pythonexe_path(); that interpreter does not see PlatformIO's own
  # site-packages, so expose them here or idf_tools.py fails to import
  # `platformio` on a fresh core dir.
  runScript = pkgs.writeShellScript "platformio-fhs-run" ''
    export PYTHONPATH="${platformio-core}/lib/python${platformio-core.python.pythonVersion}/site-packages''${PYTHONPATH:+:$PYTHONPATH}"
    export UV_CONSTRAINT=${constraints}
    export PIP_CONSTRAINT=${constraints}
    exec platformio "$@"
  '';
}
