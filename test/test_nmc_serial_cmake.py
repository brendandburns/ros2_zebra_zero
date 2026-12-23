from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


MODULE = Path(__file__).resolve().parents[1] / "cmake" / "NmcSerial.cmake"
SERIAL_DECL = "namespace serial { class Serial { public: void setBaudrate(unsigned int); }; } "
SERIAL_IMPL = SERIAL_DECL + "void serial::Serial::setBaudrate(unsigned int) {}\n"
NMC_SERIAL = SERIAL_DECL + (
    'extern "C" void nmc() { serial::Serial device; device.setBaudrate(9600); }\n'
)


@unittest.skipUnless(
    shutil.which("cmake") and shutil.which("c++"), "CMake and a C++ compiler are required"
)
class NmcSerialCmakeTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.nmc = self.root / "nmc" / "lib" / "libnewnmc.so"
        self.project = self.root / "project"
        self.project.mkdir()
        (self.project / "CMakeLists.txt").write_text(
            "cmake_minimum_required(VERSION 3.10)\n"
            "project(nmc_serial_test LANGUAGES CXX)\n"
            f'include("{MODULE.as_posix()}")\n'
            "add_library(zebra SHARED zebra.cpp)\n"
            f'target_link_libraries(zebra PRIVATE "{self.nmc.as_posix()}")\n'
            f'zebra_zero_link_nmc_serial(zebra "{self.nmc.as_posix()}")\n'
            'file(GENERATE OUTPUT "${CMAKE_BINARY_DIR}/links.txt" '
            'CONTENT "$<TARGET_PROPERTY:zebra,LINK_LIBRARIES>")\n'
            "add_executable(test_app main.cpp)\n"
            "target_link_libraries(test_app PRIVATE zebra)\n"
        )
        (self.project / "zebra.cpp").write_text(
            'extern "C" void nmc(); extern "C" void zebra() { nmc(); }\n'
        )
        (self.project / "main.cpp").write_text(
            'extern "C" void zebra(); int main() { zebra(); }\n'
        )

    def library(self, path, source):
        path.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(
            ["c++", "-shared", "-fPIC", "-x", "c++", "-", "-o", str(path)],
            input=source, text=True, check=True, capture_output=True,
        )

    def configure(self, *args, check=True):
        return subprocess.run(
            ["cmake", "-S", str(self.project), "-B", str(self.root / "build"), *args],
            text=True, check=check, capture_output=True,
        )

    def build_and_run(self):
        build = self.root / "build"
        subprocess.run(["cmake", "--build", str(build)], check=True, capture_output=True)
        subprocess.run([str(build / "test_app")], check=True, capture_output=True)
        return (build / "links.txt").read_text()

    def test_sibling_build_library_resolves_nmc_symbols(self):
        incompatible = self.root / "serial" / "libserial.so"
        serial = self.root / "serial" / "build" / "libserial.so"
        self.library(incompatible, 'extern "C" void unrelated() {}\n')
        self.library(serial, SERIAL_IMPL)
        self.library(self.nmc, NMC_SERIAL)
        self.configure()
        links = self.build_and_run()
        self.assertIn(str(serial), links)
        self.assertNotIn(str(incompatible), links)

    def test_explicit_static_library_resolves_nmc_symbols(self):
        if not shutil.which("ar"):
            self.skipTest("ar is required")
        serial = self.root / "libserial.a"
        obj = self.root / "serial.o"
        subprocess.run(
            ["c++", "-fPIC", "-c", "-x", "c++", "-", "-o", str(obj)],
            input=SERIAL_IMPL, text=True, check=True, capture_output=True,
        )
        subprocess.run(["ar", "rcs", str(serial), str(obj)], check=True, capture_output=True)
        self.library(self.nmc, NMC_SERIAL)
        self.configure(f"-DNMC_SERIAL_LIBRARY={serial}")
        self.assertIn(str(serial), self.build_and_run())

    def test_native_backend_does_not_require_serial(self):
        incompatible = self.root / "serial" / "libserial.so"
        self.library(incompatible, 'extern "C" void unrelated() {}\n')
        self.library(self.nmc, 'extern "C" void nmc() {}\n')
        self.configure()
        self.assertNotIn(str(incompatible), self.build_and_run())

    def test_explicit_incompatible_library_is_rejected(self):
        incompatible = self.root / "serial" / "libserial.so"
        self.library(incompatible, 'extern "C" void unrelated() {}\n')
        self.library(self.nmc, 'extern "C" void nmc() {}\n')
        result = self.configure(f"-DNMC_SERIAL_LIBRARY={incompatible}", check=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("does not provide serial::Serial", result.stderr)


if __name__ == "__main__":
    unittest.main()
