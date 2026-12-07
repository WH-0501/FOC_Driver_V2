#include "identification_dialog.h"
#include <QtTest>
#include <QtWidgets>
#include <QtEndian>
#include <atomic>
#include <cstring>
using namespace mt;
struct Probe {
    std::atomic<int> starts{0},stops{0},applies{0},saves{0};
    std::atomic<bool> rsFailure{false},legacy{false},holdStart{false},saveFailure{false},noTelemetry{false},wrongNode{false};
    std::atomic<int> ldMotion{0}; // 1 detailed reply, 2 legacy reply
    std::atomic<bool> dropRunningStatus{false};
    std::atomic<bool> restoredAlignment{false}, reuseRequested{false};
};
class ProbeBackend : public CanBackend {
    std::unique_ptr<CanBackend> demo_=createBackend(Connection{});
    std::shared_ptr<Probe> probe_;
  public:
    explicit ProbeBackend(std::shared_ptr<Probe> p):probe_(std::move(p)){}
    void open(const Connection &c) override {
        demo_->open(c);
        // Seed the device before session commands, as if Flash were loaded.
        if (probe_->restoredAlignment)
            demo_->send({1,pack(0,0xab,QByteArray(1,0)),0});
    }
    void close() override {demo_->close();}
    void send(const Frame &f) override {
        int c=quint8(f.bytes[1]);
        if(c==identControl){
            if(f.bytes.size()>3&&f.bytes[3]){
                ++probe_->starts;
                probe_->reuseRequested=f.bytes.size()>18 && (f.bytes[18]&1);
            } else ++probe_->stops;
        }
        if(c==0x40 && f.bytes.size()>2 && f.bytes[2]==0)++probe_->stops;
        if(c==identApply)++probe_->applies;
        if(c==0x4d)++probe_->saves;
        demo_->send(f);
    }
    std::vector<Frame> receive() override {
        std::vector<Frame> out;
        for(auto f:demo_->receive()) {
            int c=quint8(f.bytes[1]);
            if(c==0&&probe_->noTelemetry)continue;
            if(c>=identControl&&c<=identApply){
                if(probe_->legacy)continue;
                // Lose a C1 data frame but keep the dispatch ACK. Its
                // deadline falls after the pending C0 test result arrives.
                if (c==identStatus && f.bytes.size()>4 && f.bytes[4]>=2 && f.bytes[4]<=6 &&
                    probe_->dropRunningStatus.exchange(false)) continue;
                if(c==identControl&&probe_->holdStart&&f.bytes.size()>4&&quint8(f.bytes[4])==7)continue;
                if(probe_->rsFailure && (c==identControl||c==identStatus) && f.bytes.size()>4 && f.bytes[4]==7) {
                    QByteArray p(40,0);p[0]=1;p[1]=c==identControl?9:0;p[2]=8;p[3]=10;p[5]=1;p[6]=1;p[7]=1;
                    qToBigEndian<quint32>(3000,p.data()+8);
                    const float values[]={.12f,.003f,3.f};
                    for(int i=0;i<3;++i){quint32 b;memcpy(&b,&values[i],4);qToBigEndian(b,p.data()+28+4*i);}
                    f.bytes=pack(quint8(f.bytes[0]),quint8(c),p);
                }
                if(probe_->ldMotion && (c==identControl||c==identStatus) && f.bytes.size()>4 && f.bytes[4]==7) {
                    QByteArray p(46,0);p[0]=1;p[1]=c==identControl?9:0;p[2]=8;p[3]=3;p[5]=3;p[6]=2;p[7]=1;
                    qToBigEndian<quint32>(2000,p.data()+8);
                    qToBigEndian<quint32>(0x3fc00000,p.data()+12); // Rs = 1.5 ohm
                    p[40]=2;p[41]=1;
                    qToBigEndian<quint32>(0x3e000000,p.data()+42); // travel = 0.125 electrical rad
                    if (probe_->ldMotion==2) p.resize(40);
                    f.bytes=pack(quint8(f.bytes[0]),quint8(c),p);
                }
                if(probe_->wrongNode)f.node=2;
            }
            if(c==0x4d&&probe_->saveFailure)f.bytes[2]=0;
            out.push_back(f);
        }
        return out;
    }
};
class IdentificationTests : public QObject {
    Q_OBJECT
    static Session::BackendFactory factory(std::shared_ptr<Probe> p) {
        return [p](const Connection &){return std::make_unique<ProbeBackend>(p);};
    }
    static QPushButton *button(IdentificationDialog &d,const char *name){return d.findChild<QPushButton*>(name);}
    static void open(Session &s) {
        s.open({});QTRY_VERIFY(s.telemetryFresh(1));s.command(1,0xab,QByteArray(1,0));
        QTRY_VERIFY(s.parameters(1)["ab"].toObject()["ok"].toBool());
    }
    static QByteArray validReply() {
        QByteArray p(28,0);p[0]=1;p[2]=7;p[4]=3;
        const float vals[]={1.5f,.0012f,.0018f,.015f};
        for(int i=0;i<4;++i){quint32 b;std::memcpy(&b,&vals[i],4);qToBigEndian(b,p.data()+12+4*i);}
        qToBigEndian<quint32>(4600,p.data()+8);return p;
    }
  private slots:
    void initTestCase() {
        const auto path=qEnvironmentVariable("MOTORTUNE_IDENT_STYLE");
        if(!path.isEmpty()) {
            QFile file(path);QVERIFY(file.open(QIODevice::ReadOnly));
            qApp->setStyle("Fusion");qApp->setStyleSheet(QString::fromUtf8(file.readAll()));
            QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
            qApp->setFont(QFont("Microsoft YaHei UI",10));
        }
    }
    void wireAndValidation() {
        QCOMPARE(identificationStart(3,{}),QByteArray::fromHex("0103012c0bb800c8019007d003e80bb8"));
        auto c=IdentificationConfig{};c.currentTrip=.4;QVERIFY(!validateIdentification(c).isEmpty());
        QVERIFY_EXCEPTION_THROWN(identificationStart(3,c),std::invalid_argument);
        c={};c.injection=4;QVERIFY(!validateIdentification(c).isEmpty());
        c={};c.speedTrip=24;QVERIFY(!validateIdentification(c).isEmpty());
        c={};c.current=std::numeric_limits<double>::quiet_NaN();QVERIFY(!validateIdentification(c).isEmpty());
        auto p=validReply();auto o=response(identStatus,p,Version::V2);
        QVERIFY(o["valid"].toBool());QVERIFY(o["ok"].toBool());QCOMPARE(o["valid_mask"].toInt(),3);
        QCOMPARE(o["elapsed_ms"].toInt(),4600);QCOMPARE(o["rs"].toDouble(),1.5);
        QVERIFY(std::abs(o["ld"].toDouble()-.0012)<1e-8);
        QVERIFY(response(identStatus,p+QByteArray(2,0),Version::V2)["valid"].toBool());
        for(int size=0;size<28;++size)QVERIFY(!response(identStatus,p.left(size),Version::V2)["valid"].toBool());
        p[0]=2;QVERIFY(!identificationResponse(p)["valid"].toBool());p=validReply();p[2]=4;
        QVERIFY(!identificationResponse(p)["valid"].toBool());p=validReply();qToBigEndian<quint32>(0x7fc00000,p.data()+12);
        QVERIFY(!identificationResponse(p)["valid"].toBool());
        QVERIFY(!response(0x4d,QByteArray(1,0),Version::V2)["ok"].toBool());
        QVERIFY(!response(0x7e,QByteArray::fromHex("01c2"),Version::V2).contains("ok"));
    }
    void downstreamFailureMessages() {
        for(int error=12;error<=17;++error) {
            QByteArray p(40,0);p[0]=1;p[1]=9;p[2]=8;p[3]=char(error);p[5]=error<=14?4:6;p[7]=1;
            auto o=identificationResponse(p);QVERIFY(o["valid"].toBool());QVERIFY(!o["ok"].toBool());
            QCOMPARE(o["ident_error"].toInt(),error);QCOMPARE(o["failed_stage"].toInt(),error<=14?4:6);
            QVERIFY(!identificationError(error).contains("未知"));
        }
    }
    void rsFailureDiagnostics() {
        QByteArray p(40,0);p[0]=1;p[1]=9;p[2]=8;p[3]=10;p[5]=1;p[6]=1;p[7]=1;
        const float v[]={.12f,.003f,3.f};
        for(int i=0;i<3;i++){quint32 b;memcpy(&b,&v[i],4);qToBigEndian(b,p.data()+28+4*i);}
        auto o=identificationResponse(p);QVERIFY(o["valid"].toBool());QVERIFY(!o["ok"].toBool());
        QCOMPARE(o["failed_stage"].toInt(),1);QCOMPARE(o["rs_stage"].toInt(),1);
        QVERIFY(std::abs(o["rs_current_a"].toDouble()-.12)<1e-6);QCOMPARE(o["rs_voltage_v"].toDouble(),3.);
        QVERIFY(identificationError(10).contains("未达到目标"));QVERIFY(identificationError(11).contains("不稳定"));
        QVERIFY(!identificationResponse(p.left(39))["valid"].toBool());
        qToBigEndian<quint32>(0x7fc00000,p.data()+32);QVERIFY(!identificationResponse(p)["valid"].toBool());
        p=validReply();QVERIFY(identificationResponse(p)["valid"].toBool()); // legacy 28-byte reply
    }
    void rsFailureDisplaysMeasuredWindow() {
        auto p=std::make_shared<Probe>();p->rsFailure=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        auto message=d.findChild<QLabel*>("identMessage");
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains("未达到目标"),5000);
        QVERIFY(message->text().contains("0.1200 A"));QVERIFY(message->text().contains("3.0000 V"));
        QVERIFY(d.findChild<QLabel*>("identPhase")->text().contains("低电流点"));
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void completeApplyAndSave() {
        auto probe=std::make_shared<Probe>();Session s(nullptr,factory(probe));open(s);
        IdentificationDialog d(s,Version::V2,1,true);d.show();
        QSignalSpy applied(&d,&IdentificationDialog::parametersApplied),saved(&d,&IdentificationDialog::parametersSaved);
        auto start=button(d,"identStart"),apply=button(d,"identApply"),save=button(d,"identSave");
        QVERIFY(!start->isEnabled());QVERIFY(!apply->isEnabled());QVERIFY(!save->isEnabled());
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(start->isEnabled());start->click();QTRY_COMPARE(probe->starts.load(),1);
        QTest::qWait(2300); // Longer than the former 2-second command timeout.
        QVERIFY(!apply->isEnabled());
        QVERIFY(d.findChild<QLabel*>("identPhase")->text().contains("Lq") ||
                d.findChild<QLabel*>("identPhase")->text().contains("磁链"));
        QVERIFY(!save->isEnabled());QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),7000);
        QCOMPARE(d.findChild<QTableWidget*>("identResults")->item(0,1)->text(),QString("1.5"));
        QVERIFY(!save->isEnabled());apply->click();QTRY_COMPARE(applied.size(),1);QTRY_VERIFY(save->isEnabled());
        save->click();QTRY_COMPARE(saved.size(),1);QCOMPARE(probe->applies.load(),1);QCOMPARE(probe->saves.load(),1);
        QVERIFY(d.findChild<QLabel*>("identStorage")->text().contains("模拟保存成功"));
        const auto preview=qEnvironmentVariable("MOTORTUNE_IDENT_PREVIEW");if(!preview.isEmpty())QVERIFY(d.grab().save(preview));
        // Changing selection never retargets an existing dialog or leaves Apply enabled.
        s.selectNode(2);QTest::qWait(150);QVERIFY(!apply->isEnabled());QVERIFY(!save->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void rlIdentificationWithExistingAlignment_data() {
        QTest::addColumn<bool>("restored");
        QTest::newRow("saved-calibration") << true;
        QTest::newRow("explicit-legacy-confirmation") << false;
    }
    void rlIdentificationWithExistingAlignment() {
        QFETCH(bool,restored);
        auto p=std::make_shared<Probe>();p->restoredAlignment=restored;
        Session s(nullptr,factory(p));s.open({});QTRY_VERIFY(s.telemetryFresh(1));
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        auto reuse=d.findChild<QCheckBox*>("identReuseAlignment");
        if (!restored) {
            QTRY_VERIFY(reuse->isEnabled());
            QVERIFY(!button(d,"identStart")->isEnabled());
            reuse->setChecked(true);
        }
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        QTRY_VERIFY_WITH_TIMEOUT(button(d,"identApply")->isEnabled(),4000);
        QCOMPARE(p->starts.load(),1);
        QCOMPARE(p->reuseRequested.load(),!restored);
        QVERIFY(!reuse->isChecked());
        auto results=d.findChild<QTableWidget*>("identResults");
        QCOMPARE(results->item(0,1)->text(),QString("1.5"));
        QCOMPARE(results->item(1,1)->text(),QString("1.2"));
        QCOMPARE(results->item(2,1)->text(),QString("1.8"));
        QCOMPARE(results->item(3,1)->text(),QString("1.5"));
        QCOMPARE(results->item(4,1)->text(),QString("—"));
        button(d,"identApply")->click();
        QTRY_VERIFY(button(d,"identSave")->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void ldMotionDisplaysPartialRs_data() {
        QTest::addColumn<int>("reply");
        QTest::addColumn<QString>("reason");
        QTest::newRow("detailed") << 1 << QString("0.125 rad 超过 0.12 rad");
        QTest::newRow("legacy") << 2 << QString("转速或静止阶段位移超限");
    }
    void ldMotionDisplaysPartialRs() {
        QFETCH(int,reply);
        QFETCH(QString,reason);
        auto p=std::make_shared<Probe>();p->ldMotion=reply;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        auto message=d.findChild<QLabel*>("identMessage");
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains(reason),5000);
        auto results=d.findChild<QTableWidget*>("identResults");
        QCOMPARE(results->item(0,1)->text(),QString("1.5（仅供诊断）"));
        for (int i=1;i<5;++i) QCOMPARE(results->item(i,1)->text(),QString("—"));
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void stopPreemptsPendingStartAndCloseDisables() {
        auto p=std::make_shared<Probe>();p->holdStart=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true);d.show();d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();QTRY_COMPARE(p->starts.load(),1);
        button(d,"identStop")->click();QTRY_COMPARE_WITH_TIMEOUT(p->stops.load(),1,800);
        QTRY_VERIFY_WITH_TIMEOUT(d.findChild<QLabel*>("identPhase")->text().contains("已取消"),1000);
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());
        p->holdStart=false;QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        QTRY_COMPARE(p->starts.load(),2);d.reject();
        QTRY_VERIFY(!s.latest(1)->enabled);
        // Explicit status after close must observe cancellation, not a fake complete.
        QTest::qWait(100);s.command(1,identStatus,QByteArray(1,1));
        QTRY_COMPARE(s.parameters(1)["c1"].toObject()["stage"].toInt(),9);
        s.shutdown();QVERIFY(s.wait(3000));
    }
    void statusTimeoutKeepsTerminalFailureAndRetriesRead() {
        auto p=std::make_shared<Probe>();p->ldMotion=1;p->dropRunningStatus=true;
        Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();
        QSignalSpy errors(&s,&Session::commandFailed);
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        auto phase=d.findChild<QLabel*>("identPhase");
        auto message=d.findChild<QLabel*>("identMessage");
        const QString reason="0.125 rad 超过 0.12 rad";
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains(reason),5000);
        const auto terminal=phase->text();
        QTRY_COMPARE_WITH_TIMEOUT(errors.size(),1,3800);
        const auto timeout=errors.first()[1].toString();
        QVERIFY(timeout.contains("0xc1 状态查询超时"));
        QVERIFY(timeout.contains("已收到分发 ACK"));
        QVERIFY(message->text().contains(reason));
        QVERIFY(phase->text().contains("Ld"));
        QCOMPARE(d.findChild<QTableWidget*>("identResults")->item(0,1)->text(),QString("1.5（仅供诊断）"));
        QTRY_COMPARE_WITH_TIMEOUT(phase->text(),terminal,2400);
        QCOMPARE(p->starts.load(),1);
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void duplicateStartDoesNotReplaceTerminalWait() {
        auto p=std::make_shared<Probe>();Session s(nullptr,factory(p));open(s);
        QSignalSpy replies(&s,&Session::replied),errors(&s,&Session::commandFailed);
        auto first=s.command(1,identControl,identificationStart(3,{}));
        QTRY_COMPARE(p->starts.load(),1);QTest::qWait(100);
        for(const auto &reply:replies)QVERIFY(reply[0].toULongLong()!=first);
        auto second=s.command(1,identControl,identificationStart(3,{}));
        QTRY_VERIFY(!errors.empty());QCOMPARE(errors.last()[0].toULongLong(),second);
        QCOMPARE(p->starts.load(),1);
        s.command(1,0x40,QByteArray(1,0));
        auto terminal=[&]{for(const auto &reply:replies)if(reply[0].toULongLong()==first)return reply[3].toJsonObject();return QJsonObject{};};
        QTRY_COMPARE(terminal()["stage"].toInt(),9);
        QCOMPARE(terminal()["error"].toInt(),26);QVERIFY(!terminal()["ok"].toBool());
        QCOMPARE(errors.size(),1);s.shutdown();QVERIFY(s.wait(3000));
    }
    void missingTerminalCannotApplyPolledResult() {
        auto p=std::make_shared<Probe>();p->holdStart=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();
        d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        QTRY_VERIFY_WITH_TIMEOUT(d.findChild<QLabel*>("identPhase")->text().contains("辨识完成"),5000);
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void legacyFirmwareAckCannotEnableStart() {
        auto p=std::make_shared<Probe>();p->legacy=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,false);d.show();d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY_WITH_TIMEOUT(d.findChild<QLabel*>("identMessage")->text().contains("超时"),3500);
        QVERIFY(!button(d,"identStart")->isEnabled());QVERIFY(!button(d,"identApply")->isEnabled());
        QCOMPARE(p->starts.load(),0);button(d,"identStop")->click();QTRY_COMPARE(p->stops.load(),1);
        d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void otherNodeReplyCannotUnlockControls() {
        auto p=std::make_shared<Probe>();p->wrongNode=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,false);d.show();d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QTRY_VERIFY_WITH_TIMEOUT(d.findChild<QLabel*>("identMessage")->text().contains("超时"),3500);
        QVERIFY(!button(d,"identStart")->isEnabled());QVERIFY(!button(d,"identApply")->isEnabled());
        QCOMPARE(p->starts.load(),0);d.reject();s.shutdown();QVERIFY(s.wait(3000));
    }
    void saveFailureAndDisconnectInvalidate() {
        auto p=std::make_shared<Probe>();p->saveFailure=true;Session s(nullptr,factory(p));open(s);
        IdentificationDialog d(s,Version::V2,1,true,nullptr,1);d.show();d.findChild<QCheckBox*>("identSafe")->setChecked(true);
        QSignalSpy saved(&d,&IdentificationDialog::parametersSaved);
        QTRY_VERIFY(button(d,"identStart")->isEnabled());button(d,"identStart")->click();
        QTRY_VERIFY_WITH_TIMEOUT(button(d,"identApply")->isEnabled(),5000);button(d,"identApply")->click();
        QTRY_VERIFY(button(d,"identSave")->isEnabled());button(d,"identSave")->click();
        QTRY_VERIFY(d.findChild<QLabel*>("identMessage")->text().contains("拒绝"));QCOMPARE(saved.size(),0);
        QVERIFY(!d.findChild<QLabel*>("identStorage")->text().contains("保存成功"));
        s.shutdown();QVERIFY(s.wait(3000));QTest::qWait(100);
        QVERIFY(!button(d,"identApply")->isEnabled());QVERIFY(!button(d,"identSave")->isEnabled());d.reject();
    }
    void sessionGatesStaleBroadcastAndV1() {
        auto p=std::make_shared<Probe>();Session s(nullptr,factory(p));open(s);QSignalSpy errors(&s,&Session::commandFailed);
        s.command(0,identControl,identificationStart(3,{}));QTRY_COMPARE(errors.size(),1);QCOMPARE(p->starts.load(),0);
        p->noTelemetry=true;QTest::qWait(850);
        s.command(1,identControl,identificationStart(3,{}));QTRY_COMPARE(errors.size(),2);QCOMPARE(p->starts.load(),0);
        s.command(1,identControl,QByteArray::fromHex("0100"));QTRY_COMPARE(p->stops.load(),1);
        s.shutdown();QVERIFY(s.wait(3000));
        Connection c;c.version=Version::V1;p->noTelemetry=false;s.open(c);QTRY_VERIFY(s.telemetryFresh(1));
        auto before=errors.size();s.command(1,identControl,identificationStart(3,{}));QTRY_COMPARE(errors.size(),before+1);
        QCOMPARE(p->starts.load(),0);s.shutdown();QVERIFY(s.wait(3000));
    }
};
QTEST_MAIN(IdentificationTests)
#include "identification_tests.moc"
