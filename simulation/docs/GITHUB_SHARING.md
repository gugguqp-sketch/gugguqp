# GitHub 공유 방법

대상: https://github.com/gugguqp-sketch/gugguqp

## 공유할 내용

현재 실행 코드·모든 버전의 맵/설정·날짜별 기록·팀원 설명서·11월2일 최신 실제 전체 주행과 배경 검사·이전 공유 사본을 올린다. CARLA 본체, 개인 가상환경, 다운로드, SSH 개인키, 전체817MB 실행 기록은 제외한다. `.gitignore`가 이 파일들을 구분한다.

원격 저장소의 예전 기록은 지우지 않는다. 최신 코드는 `simulation/` 아래에 두고, 첫 화면 README에서 실행 설명서로 연결하는 구성을 사용한다. Git 커밋 날짜를 과거로 조작하지 않고, 작업 날짜는 CHANGELOG와 docs/history에 기록한다.

## 1. SSH 연결

등록할 것은 `.pub`로 끝나는 공개키다. 개인키나 비밀번호·인증번호를 다른 사람에게 보내지 않는다. GitHub 프로필 → Settings → SSH and GPG keys에서 확인한다.

이 PC의 공개키가 이미 `NJM521595`에 등록돼 있는 것을 공개 GitHub API로 확인했고, 사용자가 키 잠금을 해제한 후 SSH 인증과 저장소 clone도 확인했다. 같은 키를 다시 추가할 필요 없다. `Key is already in use`가 나오면 기존 키를 바로 삭제하지 말고 연결 계정부터 확인한다.

```bash
ssh -T git@github.com
```

`Hi ...! You've successfully authenticated`가 인증 성공이다. 뒤의 `does not provide shell access`는 정상 안내다. SSH 테스트 명령은 성공 메시지가 나와도 종료코드1일 수 있다. 인증 성공과 저장소 쓰기 권한은 별개이므로 해당 저장소의 Collaborator인지도 확인한다.

[GitHub 공식 SSH 테스트](https://docs.github.com/en/authentication/connecting-to-github-with-ssh/testing-your-ssh-connection), [키 중복 안내](https://docs.github.com/en/authentication/troubleshooting-ssh/error-key-already-in-use).

## 2. 권장: Git으로 업로드

이미 비공개 저장소가 있으므로 먼저 clone해서 기존 이력을 이어받는다. 초기화한 다른 저장소를 `--force`로 덮어쓰지 않는다.

```bash
git clone git@github.com:gugguqp-sketch/gugguqp.git
cd gugguqp
```

검증된 공유 폴더를 그 안의 `simulation/`으로 복사한다. 로컬 `carla-0.9.15/`나 `.venv-carla/`를 복사하지 않는다. 준비한 `simulation/`만 명시적으로 추가한다.

```bash
git status
git add simulation README.md
git diff --cached --stat
git commit -m "Share CARLA simulation and dated team handoff (2026-11-02)"
git push origin main
```

원격 기본 브랜치가main이 아니거나 보호 설정이 있으면 실제 브랜치를 먼저 확인한다. 거절됐다고 `--force`를 쓰지 않는다. 웹 로그인과 터미널 SSH 인증은 서로 다르다.

[GitHub 공식 기존 파일 업로드](https://docs.github.com/en/repositories/working-with-files/managing-files/adding-a-file-to-a-repository).

## 3. 인증이 당장 안 되면 ZIP으로 공유

준비된 `carla-team-2026-11-02.zip`을 GitHub **Add file → Upload files**에서 업로드할 수 있다. `README_UPLOAD.md`도 함께 올리면 팀원이 ZIP 안에 무엇이 있는지 알 수 있다. 이 방식은 ZIP 내부 코드가 GitHub 화면에서 개별 파일로 보이지 않는 임시 대안이다. 나중에 인증을 연결하면 위 권장 구조로 게시한다.

브라우저 업로드는 파일당25MiB, 일반 Git은100MiB 제한이 있다. 배포 ZIP 크기를 확인한 뒤 올린다. 전체 CARLA를 올리기 위해 파일을 억지로 나누거나 비공개 키를 넣지 않는다. [공식 업로드 제한](https://docs.github.com/en/repositories/working-with-files/managing-files/adding-a-file-to-a-repository).

## 4. 팀원에게 전달

저장소가 비공개라면 Settings → Collaborators에서 팀원 GitHub 계정을 초대하고 팀원이 수락해야 한다. 팀원에게는 저장소 주소와 `simulation/docs/TEAM_UBUNTU_SETUP.md`를 알려주면 된다. SSH 개인키를 전달할 필요 없다. 팀원은 자기 계정·자기 PC 환경을 사용한다.
