{
  description = "Środowisko deweloperskie dla GUI Telemetrii Drona";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        pythonEnv = pkgs.python3.withPackages (ps: with ps; [
          pyserial
          pillow
          tkinter
        ]);
      in
      {
        devShells.default = pkgs.mkShell {
          buildInputs = [
            pythonEnv
          ];

          shellHook = ''
            echo "--- Drone GUI Development Environment ---"
            echo "Dostępne biblioteki: pyserial, pillow, tkinter"
            echo "Aby uruchomić aplikację, wpisz: python drone_tool_gui.py"
          '';
        };
      }
    );
}
