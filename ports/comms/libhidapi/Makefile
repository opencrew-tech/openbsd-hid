COMMENT =	library for communicating with USB and Bluetooth HID devices

# XXX Any consumer should be patched to use hidapi_hid_init() instead of
# hid_init(3) to avoid conflict with base usbhid(3).

V =		0.16.0
PKGNAME =	libhidapi-${V}

DIST_TUPLE =	github libusb hidapi hidapi-${V} .

SHARED_LIBS +=	hidapi			2.0 # 0.0

CATEGORIES =	comms

# GPLv3, BSD-style, or more liberal original HIDAPI license
# chosen at the discretion of the user of HIDAPI
PERMIT_PACKAGE =	Yes

WANTLIB += c pthread

MODULES =	devel/cmake

CONFIGURE_ARGS +=	-DHIDAPI_BUILD_HIDTEST=ON \
			-DHIDAPI_WITH_LIBUSB=OFF

DOCDIR =	${PREFIX}/share/doc/hidapi


post-extract:
	@mkdir ${WRKSRC}/openbsd
	@cp ${FILESDIR}/{CMakeLists.txt,hid.c} ${WRKSRC}/openbsd/

post-install:
	${INSTALL_DATA_DIR} ${DOCDIR}
	cd ${WRKSRC}; ${INSTALL_DATA} LICENSE* README.md AUTHORS.txt ${DOCDIR}/

do-test:
	cd ${WRKBUILD}/hidtest && ./hidtest

.include <bsd.port.mk>
