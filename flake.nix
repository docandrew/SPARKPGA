{
  description = "SPARKPGA — Zero-FPU, zero-heap SPARK/Ada 2022 3D PGA & Rational Trig math core";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { self, nixpkgs }:
    let
      supportedSystems = [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ];
      forAllSystems = nixpkgs.lib.genAttrs supportedSystems;
    in {
      devShells = forAllSystems (system:
        let
          pkgs = import nixpkgs { inherit system; };
        in {
          default = pkgs.mkShell {
            packages = [
              pkgs.gnat
              pkgs.gprbuild
              pkgs.alire
              pkgs.gnumake
            ] ++ pkgs.lib.optionals pkgs.stdenv.isLinux [
              pkgs.binutils
            ];
            shellHook = ''
              echo "SPARKPGA development shell"
              echo "  Build:     make build"
              echo "  Tests:     make test"
              echo "  Zero-FPU:  make check-no-fpu"
              echo "  Benchmark: make bench"
            '';
          };
        });
    };
}
