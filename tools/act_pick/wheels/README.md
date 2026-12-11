# causal-conv1d 공유 휠

2026-12-10에 만든 `causal_conv1d-1.7.0-cp312-cp312-linux_x86_64.whl`은 Linux x86_64, Python 3.12, torch 2.11.0+cu128, NVIDIA sm_120(RTX 50 계열, 팀 RTX 5060 Laptop)용이다. SHA-256은 `84a0683168d0ff553b73f3f23328be49dfc2b260f8fcc56abc4f7eced3e42de5`이며 이 디렉터리에서 `sha256sum -c SHA256SUMS`로 확인한다.

## 빌드 참고 (재현 미검증)

정확한 당시 명령은 기록되지 않았다. 아래는 `~/.cache/lens_fastpath/`의 소스와 도구를 바탕으로 재구성한 절차다.

1. 별도 작업 디렉터리에 causal-conv1d 1.7.0 소스를 준비한다. 캐시에 소스 아카이브와 로컬 빌드에 사용한 `causal-conv1d-1.7.0/` 트리가 있다.
2. Python 3.12와 torch 2.11.0+cu128이 설치된 빌드 환경에 pip, setuptools, wheel, packaging, ninja 및 C++ 컴파일러를 준비한다. 캐시의 `cuda-12.8/` 도구를 `CUDA_HOME`과 `PATH`에 지정한다. 캐시에 CUDA 12.8의 nvcc, cudart, CCCL 아카이브도 있다.
3. 캐시의 로컬 `setup.py`는 CUDA 아키텍처 플래그를 `-gencode arch=compute_120,code=sm_120` 한 쌍으로 지정한다. 같은 변경을 작업 복사본에 적용하고, 그 디렉터리에서 빌드한다.

   ```bash
   export CUDA_HOME="$HOME/.cache/lens_fastpath/cuda-12.8"
   export PATH="$CUDA_HOME/bin:$PATH"
   CAUSAL_CONV1D_FORCE_BUILD=TRUE python -m pip wheel --no-build-isolation --no-deps . -w dist
   ```

4. 생성된 휠의 확장 모듈을 `cuobjdump --list-elf`로 검사해 sm_120 cubin을 확인한다. 위 체크섬은 이 디렉터리의 배포 파일에 해당한다.
