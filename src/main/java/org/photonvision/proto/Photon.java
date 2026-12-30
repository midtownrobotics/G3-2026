package org.photonvision.proto;

import java.io.IOException;
import org.wpilib.math.geometry.proto.detail.ProtobufGeometry3dDescriptor;
import org.wpilib.math.geometry.proto.detail.ProtobufTransform3d;
import us.hebi.quickbuf.Descriptors;
import us.hebi.quickbuf.FieldName;
import us.hebi.quickbuf.InvalidProtocolBufferException;
import us.hebi.quickbuf.JsonSink;
import us.hebi.quickbuf.JsonSource;
import us.hebi.quickbuf.MessageFactory;
import us.hebi.quickbuf.ProtoMessage;
import us.hebi.quickbuf.ProtoSink;
import us.hebi.quickbuf.ProtoSource;
import us.hebi.quickbuf.ProtoUtil;
import us.hebi.quickbuf.RepeatedByte;
import us.hebi.quickbuf.RepeatedDouble;
import us.hebi.quickbuf.RepeatedInt;
import us.hebi.quickbuf.RepeatedMessage;
import us.hebi.quickbuf.Utf8String;

public final class Photon {
  private static final RepeatedByte descriptorData = ProtoUtil.decodeBase64(5442,
    "CgxwaG90b24ucHJvdG8SEnBob3RvbnZpc2lvbi5wcm90bxohd3BpbWF0aC9wcm90b2J1Zi9nZW9tZXRy" +
    "eTNkLnByb3RvIjIKFFByb3RvYnVmVGFyZ2V0Q29ybmVyEgwKAXgYASABKAFSAXgSDAoBeRgCIAEoAVIB" +
    "eSKKAgoRUHJvdG9idWZQTlBSZXN1bHQSMgoEYmVzdBgCIAEoCzIeLndwaS5wcm90by5Qcm90b2J1ZlRy" +
    "YW5zZm9ybTNkUgRiZXN0EiYKD2Jlc3RfcmVwcm9qX2VychgDIAEoAVINYmVzdFJlcHJvakVychI1CgNh" +
    "bHQYBCABKAsyHi53cGkucHJvdG8uUHJvdG9idWZUcmFuc2Zvcm0zZEgAUgNhbHSIAQESKQoOYWx0X3Jl" +
    "cHJval9lcnIYBSABKAFIAVIMYWx0UmVwcm9qRXJyiAEBEhwKCWFtYmlndWl0eRgGIAEoAVIJYW1iaWd1" +
    "aXR5QgYKBF9hbHRCEQoPX2FsdF9yZXByb2pfZXJyIpgBChxQcm90b2J1Zk11bHRpVGFyZ2V0UE5QUmVz" +
    "dWx0EkwKDmVzdGltYXRlZF9wb3NlGAEgASgLMiUucGhvdG9udmlzaW9uLnByb3RvLlByb3RvYnVmUE5Q" +
    "UmVzdWx0Ug1lc3RpbWF0ZWRQb3NlEioKEWZpZHVjaWFsX2lkc191c2VkGAIgAygFUg9maWR1Y2lhbElk" +
    "c1VzZWQi4wQKG1Byb3RvYnVmUGhvdG9uVHJhY2tlZFRhcmdldBIQCgN5YXcYASABKAFSA3lhdxIUCgVw" +
    "aXRjaBgCIAEoAVIFcGl0Y2gSEgoEYXJlYRgDIAEoAVIEYXJlYRISCgRza2V3GAQgASgBUgRza2V3Eh8K" +
    "C2ZpZHVjaWFsX2lkGAUgASgFUgpmaWR1Y2lhbElkElEKFWJlc3RfY2FtZXJhX3RvX3RhcmdldBgGIAEo" +
    "CzIeLndwaS5wcm90by5Qcm90b2J1ZlRyYW5zZm9ybTNkUhJiZXN0Q2FtZXJhVG9UYXJnZXQSTwoUYWx0" +
    "X2NhbWVyYV90b190YXJnZXQYByABKAsyHi53cGkucHJvdG8uUHJvdG9idWZUcmFuc2Zvcm0zZFIRYWx0" +
    "Q2FtZXJhVG9UYXJnZXQSJQoOcG9zZV9hbWJpZ3VpdHkYCCABKAFSDXBvc2VBbWJpZ3VpdHkSWwoVbWlu" +
    "X2FyZWFfcmVjdF9jb3JuZXJzGAkgAygLMigucGhvdG9udmlzaW9uLnByb3RvLlByb3RvYnVmVGFyZ2V0" +
    "Q29ybmVyUhJtaW5BcmVhUmVjdENvcm5lcnMSUwoQZGV0ZWN0ZWRfY29ybmVycxgKIAMoCzIoLnBob3Rv" +
    "bnZpc2lvbi5wcm90by5Qcm90b2J1ZlRhcmdldENvcm5lclIPZGV0ZWN0ZWRDb3JuZXJzEigKEG9ial9k" +
    "ZXRlY3Rpb25faWQYCyABKAVSDm9iakRldGVjdGlvbklkEiwKEm9ial9kZXRlY3Rpb25fY29uZhgMIAEo" +
    "AlIQb2JqRGV0ZWN0aW9uQ29uZiLdAwocUHJvdG9idWZQaG90b25QaXBlbGluZVJlc3VsdBIhCgpsYXRl",
    "bmN5X21zGAEgASgBQgIYAVIJbGF0ZW5jeU1zEkkKB3RhcmdldHMYAiADKAsyLy5waG90b252aXNpb24u" +
    "cHJvdG8uUHJvdG9idWZQaG90b25UcmFja2VkVGFyZ2V0Ugd0YXJnZXRzEmUKE211bHRpX3RhcmdldF9y" +
    "ZXN1bHQYAyABKAsyMC5waG90b252aXNpb24ucHJvdG8uUHJvdG9idWZNdWx0aVRhcmdldFBOUFJlc3Vs" +
    "dEgAUhFtdWx0aVRhcmdldFJlc3VsdIgBARIfCgtzZXF1ZW5jZV9pZBgEIAEoA1IKc2VxdWVuY2VJZBI2" +
    "ChdjYXB0dXJlX3RpbWVzdGFtcF9uYW5vcxgFIAEoA1IVY2FwdHVyZVRpbWVzdGFtcE5hbm9zEjsKGm50" +
    "X3B1Ymxpc2hfdGltZXN0YW1wX25hbm9zGAYgASgDUhdudFB1Ymxpc2hUaW1lc3RhbXBOYW5vcxI6Chp0" +
    "aW1lX3NpbmNlX2xhc3RfcG9uZ19uYW5vcxgHIAEoA1IWdGltZVNpbmNlTGFzdFBvbmdOYW5vc0IWChRf" +
    "bXVsdGlfdGFyZ2V0X3Jlc3VsdCLBAwoVUHJvdG9idWZEZXZpY2VNZXRyaWNzEhkKCGNwdV90ZW1wGAEg" +
    "ASgBUgdjcHVUZW1wEhkKCGNwdV91dGlsGAIgASgBUgdjcHVVdGlsEhcKB2NwdV90aHIYAyABKAlSBmNw" +
    "dVRochIXCgdyYW1fbWVtGAQgASgBUgZyYW1NZW0SGQoIcmFtX3V0aWwYBSABKAFSB3JhbVV0aWwSFwoH" +
    "Z3B1X21lbRgGIAEoAVIGZ3B1TWVtEiAKDGdwdV9tZW1fdXRpbBgHIAEoAVIKZ3B1TWVtVXRpbBIiCg1k" +
    "aXNrX3V0aWxfcGN0GAggASgBUgtkaXNrVXRpbFBjdBIbCglucHVfdXNhZ2UYCSADKAFSCG5wdVVzYWdl" +
    "Eh0KCmlwX2FkZHJlc3MYCiABKAlSCWlwQWRkcmVzcxIWCgZ1cHRpbWUYCyABKAFSBnVwdGltZRIiCg1z" +
    "ZW50X2JpdF9yYXRlGAwgASgBUgtzZW50Qml0UmF0ZRIiCg1yZWN2X2JpdF9yYXRlGA0gASgBUgtyZWN2" +
    "Qml0UmF0ZRIqChFkaXNrX3VzYWJsZV9zcGFjZRgOIAEoAVIPZGlza1VzYWJsZVNwYWNlQhgKFm9yZy5w" +
    "aG90b252aXNpb24ucHJvdG9K8hkKBhIEEQBWAQqaBQoBDBIDEQASMo8FCiBDb3B5cmlnaHQgKEMpIFBo" +
    "b3RvbiBWaXNpb24uCgogVGhpcyBwcm9ncmFtIGlzIGZyZWUgc29mdHdhcmU6IHlvdSBjYW4gcmVkaXN0" +
    "cmlidXRlIGl0IGFuZC9vciBtb2RpZnkKIGl0IHVuZGVyIHRoZSB0ZXJtcyBvZiB0aGUgR05VIEdlbmVy" +
    "YWwgUHVibGljIExpY2Vuc2UgYXMgcHVibGlzaGVkIGJ5CiB0aGUgRnJlZSBTb2Z0d2FyZSBGb3VuZGF0" +
    "aW9uLCBlaXRoZXIgdmVyc2lvbiAzIG9mIHRoZSBMaWNlbnNlLCBvcgogKGF0IHlvdXIgb3B0aW9uKSBh",
    "bnkgbGF0ZXIgdmVyc2lvbi4KCiBUaGlzIHByb2dyYW0gaXMgZGlzdHJpYnV0ZWQgaW4gdGhlIGhvcGUg" +
    "dGhhdCBpdCB3aWxsIGJlIHVzZWZ1bCwKIGJ1dCBXSVRIT1VUIEFOWSBXQVJSQU5UWTsgd2l0aG91dCBl" +
    "dmVuIHRoZSBpbXBsaWVkIHdhcnJhbnR5IG9mCiBNRVJDSEFOVEFCSUxJVFkgb3IgRklUTkVTUyBGT1Ig" +
    "QSBQQVJUSUNVTEFSIFBVUlBPU0UuICBTZWUgdGhlCiBHTlUgR2VuZXJhbCBQdWJsaWMgTGljZW5zZSBm" +
    "b3IgbW9yZSBkZXRhaWxzLgoKIFlvdSBzaG91bGQgaGF2ZSByZWNlaXZlZCBhIGNvcHkgb2YgdGhlIEdO" +
    "VSBHZW5lcmFsIFB1YmxpYyBMaWNlbnNlCiBhbG9uZyB3aXRoIHRoaXMgcHJvZ3JhbS4gIElmIG5vdCwg" +
    "c2VlIDxodHRwczovL3d3dy5nbnUub3JnL2xpY2Vuc2VzLz4uCgoICgECEgMTABsKCQoCAwASAxUAKwoI" +
    "CgEIEgMXAC8KCQoCCAESAxcALwoKCgIEABIEGQAcAQoKCgMEAAESAxkIHAoLCgQEAAIAEgMaAg8KDAoF" +
    "BAACAAUSAxoCCAoMCgUEAAIAARIDGgkKCgwKBQQAAgADEgMaDQ4KCwoEBAACARIDGwIPCgwKBQQAAgEF" +
    "EgMbAggKDAoFBAACAQESAxsJCgoMCgUEAAIBAxIDGw0OCgoKAgQBEgQeACQBCgoKAwQBARIDHggZCgsK" +
    "BAQBAgASAx8CKQoMCgUEAQIABhIDHwIfCgwKBQQBAgABEgMfICQKDAoFBAECAAMSAx8nKAoLCgQEAQIB" +
    "EgMgAh0KDAoFBAECAQUSAyACCAoMCgUEAQIBARIDIAkYCgwKBQQBAgEDEgMgGxwKCwoEBAECAhIDIQIx" +
    "CgwKBQQBAgIEEgMhAgoKDAoFBAECAgYSAyELKAoMCgUEAQICARIDISksCgwKBQQBAgIDEgMhLzAKCwoE" +
    "BAECAxIDIgIlCgwKBQQBAgMEEgMiAgoKDAoFBAECAwUSAyILEQoMCgUEAQIDARIDIhIgCgwKBQQBAgMD" +
    "EgMiIyQKCwoEBAECBBIDIwIXCgwKBQQBAgQFEgMjAggKDAoFBAECBAESAyMJEgoMCgUEAQIEAxIDIxUW" +
    "CgoKAgQCEgQmACkBCgoKAwQCARIDJggkCgsKBAQCAgASAycCJwoMCgUEAgIABhIDJwITCgwKBQQCAgAB" +
    "EgMnFCIKDAoFBAICAAMSAyclJgoLCgQEAgIBEgMoAicKDAoFBAICAQQSAygCCgoMCgUEAgIBBRIDKAsQ" +
    "CgwKBQQCAgEBEgMoESIKDAoFBAICAQMSAyglJgoKCgIEAxIEKwA5AQoKCgMEAwESAysIIwoLCgQEAwIA" +
    "EgMsAhEKDAoFBAMCAAUSAywCCAoMCgUEAwIAARIDLAkMCgwKBQQDAgADEgMsDxAKCwoEBAMCARIDLQIT" +
    "CgwKBQQDAgEFEgMtAggKDAoFBAMCAQESAy0JDgoMCgUEAwIBAxIDLRESCgsKBAQDAgISAy4CEgoMCgUE",
    "AwICBRIDLgIICgwKBQQDAgIBEgMuCQ0KDAoFBAMCAgMSAy4QEQoLCgQEAwIDEgMvAhIKDAoFBAMCAwUS" +
    "Ay8CCAoMCgUEAwIDARIDLwkNCgwKBQQDAgMDEgMvEBEKCwoEBAMCBBIDMAIYCgwKBQQDAgQFEgMwAgcK" +
    "DAoFBAMCBAESAzAIEwoMCgUEAwIEAxIDMBYXCgsKBAQDAgUSAzECOgoMCgUEAwIFBhIDMQIfCgwKBQQD" +
    "AgUBEgMxIDUKDAoFBAMCBQMSAzE4OQoLCgQEAwIGEgMyAjkKDAoFBAMCBgYSAzICHwoMCgUEAwIGARID" +
    "MiA0CgwKBQQDAgYDEgMyNzgKCwoEBAMCBxIDMwIcCgwKBQQDAgcFEgMzAggKDAoFBAMCBwESAzMJFwoM" +
    "CgUEAwIHAxIDMxobCgsKBAQDAggSAzQCOgoMCgUEAwIIBBIDNAIKCgwKBQQDAggGEgM0Cx8KDAoFBAMC" +
    "CAESAzQgNQoMCgUEAwIIAxIDNDg5CgsKBAQDAgkSAzUCNgoMCgUEAwIJBBIDNQIKCgwKBQQDAgkGEgM1" +
    "Cx8KDAoFBAMCCQESAzUgMAoMCgUEAwIJAxIDNTM1CgsKBAQDAgoSAzcCHgoMCgUEAwIKBRIDNwIHCgwK" +
    "BQQDAgoBEgM3CBgKDAoFBAMCCgMSAzcbHQoLCgQEAwILEgM4AiAKDAoFBAMCCwUSAzgCBwoMCgUEAwIL" +
    "ARIDOAgaCgwKBQQDAgsDEgM4HR8KCgoCBAQSBDsARQEKCgoDBAQBEgM7CCQKCwoEBAQCABIDPAIsCgwK" +
    "BQQEAgAFEgM8AggKDAoFBAQCAAESAzwJEwoMCgUEBAIAAxIDPBYXCgwKBQQEAgAIEgM8GCsKDQoGBAQC" +
    "AAgDEgM8GSoKCwoEBAQCARIDPgIzCgwKBQQEAgEEEgM+AgoKDAoFBAQCAQYSAz4LJgoMCgUEBAIBARID" +
    "PicuCgwKBQQEAgEDEgM+MTIKCwoEBAQCAhIDPwJACgwKBQQEAgIEEgM/AgoKDAoFBAQCAgYSAz8LJwoM" +
    "CgUEBAICARIDPyg7CgwKBQQEAgIDEgM/Pj8KCwoEBAQCAxIDQQIYCgwKBQQEAgMFEgNBAgcKDAoFBAQC" +
    "AwESA0EIEwoMCgUEBAIDAxIDQRYXCgsKBAQEAgQSA0ICJAoMCgUEBAIEBRIDQgIHCgwKBQQEAgQBEgNC" +
    "CB8KDAoFBAQCBAMSA0IiIwoLCgQEBAIFEgNDAicKDAoFBAQCBQUSA0MCBwoMCgUEBAIFARIDQwgiCgwK" +
    "BQQEAgUDEgNDJSYKCwoEBAQCBhIDRAInCgwKBQQEAgYFEgNEAgcKDAoFBAQCBgESA0QIIgoMCgUEBAIG" +
    "AxIDRCUmCgoKAgQFEgRHAFYBCgoKAwQFARIDRwgdCgsKBAQFAgASA0gCFgoMCgUEBQIABRIDSAIICgwK" +
    "BQQFAgABEgNICREKDAoFBAUCAAMSA0gUFQoLCgQEBQIBEgNJAhYKDAoFBAUCAQUSA0kCCAoMCgUEBQIB" +
    "ARIDSQkRCgwKBQQFAgEDEgNJFBUKCwoEBAUCAhIDSgIVCgwKBQQFAgIFEgNKAggKDAoFBAUCAgESA0oJ",
    "EAoMCgUEBQICAxIDShMUCgsKBAQFAgMSA0sCFQoMCgUEBQIDBRIDSwIICgwKBQQFAgMBEgNLCRAKDAoF" +
    "BAUCAwMSA0sTFAoLCgQEBQIEEgNMAhYKDAoFBAUCBAUSA0wCCAoMCgUEBQIEARIDTAkRCgwKBQQFAgQD" +
    "EgNMFBUKCwoEBAUCBRIDTQIVCgwKBQQFAgUFEgNNAggKDAoFBAUCBQESA00JEAoMCgUEBQIFAxIDTRMU" +
    "CgsKBAQFAgYSA04CGgoMCgUEBQIGBRIDTgIICgwKBQQFAgYBEgNOCRUKDAoFBAUCBgMSA04YGQoLCgQE" +
    "BQIHEgNPAhsKDAoFBAUCBwUSA08CCAoMCgUEBQIHARIDTwkWCgwKBQQFAgcDEgNPGRoKCwoEBAUCCBID" +
    "UAIgCgwKBQQFAggEEgNQAgoKDAoFBAUCCAUSA1ALEQoMCgUEBQIIARIDUBIbCgwKBQQFAggDEgNQHh8K" +
    "CwoEBAUCCRIDUQIZCgwKBQQFAgkFEgNRAggKDAoFBAUCCQESA1EJEwoMCgUEBQIJAxIDURYYCgsKBAQF" +
    "AgoSA1ICFQoMCgUEBQIKBRIDUgIICgwKBQQFAgoBEgNSCQ8KDAoFBAUCCgMSA1ISFAoLCgQEBQILEgNT" +
    "AhwKDAoFBAUCCwUSA1MCCAoMCgUEBQILARIDUwkWCgwKBQQFAgsDEgNTGRsKCwoEBAUCDBIDVAIcCgwK" +
    "BQQFAgwFEgNUAggKDAoFBAUCDAESA1QJFgoMCgUEBQIMAxIDVBkbCgsKBAQFAg0SA1UCIAoMCgUEBQIN" +
    "BRIDVQIICgwKBQQFAg0BEgNVCRoKDAoFBAUCDQMSA1UdH2IGcHJvdG8z");

  static final Descriptors.FileDescriptor descriptor = Descriptors.FileDescriptor.internalBuildGeneratedFileFrom("photon.proto", "photonvision.proto", descriptorData, ProtobufGeometry3dDescriptor.getDescriptor());

  static final Descriptors.Descriptor photonvision_proto_ProtobufTargetCorner_descriptor = descriptor.internalContainedType(71, 50, "ProtobufTargetCorner", "photonvision.proto.ProtobufTargetCorner");

  static final Descriptors.Descriptor photonvision_proto_ProtobufPNPResult_descriptor = descriptor.internalContainedType(124, 266, "ProtobufPNPResult", "photonvision.proto.ProtobufPNPResult");

  static final Descriptors.Descriptor photonvision_proto_ProtobufMultiTargetPNPResult_descriptor = descriptor.internalContainedType(393, 152, "ProtobufMultiTargetPNPResult", "photonvision.proto.ProtobufMultiTargetPNPResult");

  static final Descriptors.Descriptor photonvision_proto_ProtobufPhotonTrackedTarget_descriptor = descriptor.internalContainedType(548, 611, "ProtobufPhotonTrackedTarget", "photonvision.proto.ProtobufPhotonTrackedTarget");

  static final Descriptors.Descriptor photonvision_proto_ProtobufPhotonPipelineResult_descriptor = descriptor.internalContainedType(1162, 477, "ProtobufPhotonPipelineResult", "photonvision.proto.ProtobufPhotonPipelineResult");

  static final Descriptors.Descriptor photonvision_proto_ProtobufDeviceMetrics_descriptor = descriptor.internalContainedType(1642, 449, "ProtobufDeviceMetrics", "photonvision.proto.ProtobufDeviceMetrics");

  public static Descriptors.FileDescriptor getDescriptor() {
    return descriptor;
  }

  public static final class ProtobufTargetCorner extends ProtoMessage<ProtobufTargetCorner> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private double x;

    private double y;

    private ProtobufTargetCorner() {
    }

    public static ProtobufTargetCorner newInstance() {
      return new ProtobufTargetCorner();
    }

    public boolean hasX() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufTargetCorner clearX() {
      bitField0_ &= ~0x00000001;
      x = 0D;
      return this;
    }

    public double getX() {
      return x;
    }

    public ProtobufTargetCorner setX(final double value) {
      bitField0_ |= 0x00000001;
      x = value;
      return this;
    }

    public boolean hasY() {
      return (bitField0_ & 0x00000002) != 0;
    }

    public ProtobufTargetCorner clearY() {
      bitField0_ &= ~0x00000002;
      y = 0D;
      return this;
    }

    public double getY() {
      return y;
    }

    public ProtobufTargetCorner setY(final double value) {
      bitField0_ |= 0x00000002;
      y = value;
      return this;
    }

    @Override
    public ProtobufTargetCorner copyFrom(final ProtobufTargetCorner other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        x = other.x;
        y = other.y;
      }
      return this;
    }

    @Override
    public ProtobufTargetCorner mergeFrom(final ProtobufTargetCorner other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasX()) {
        setX(other.x);
      }
      if (other.hasY()) {
        setY(other.y);
      }
      return this;
    }

    @Override
    public ProtobufTargetCorner clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      x = 0D;
      y = 0D;
      return this;
    }

    @Override
    public ProtobufTargetCorner clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufTargetCorner)) {
        return false;
      }
      ProtobufTargetCorner other = (ProtobufTargetCorner) o;
      return bitField0_ == other.bitField0_
        && (!hasX() || ProtoUtil.isEqual(x, other.x))
        && (!hasY() || ProtoUtil.isEqual(y, other.y));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 9);
        output.writeDoubleNoTag(x);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRawByte((byte) 17);
        output.writeDoubleNoTag(y);
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000001) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000002) != 0) {
        size += 9;
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufTargetCorner mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 9: {

            x = input.readDouble();
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 17) {
              break;
            }
          }
          case 17: {

            y = input.readDouble();
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeDouble(FieldNames.x, x);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeDouble(FieldNames.y, y);
      }
      output.endObject();
    }

    @Override
    public ProtobufTargetCorner mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case 120: {
            if (input.isAtField(FieldNames.x)) {
              if (!input.trySkipNullValue()) {
                x = input.readDouble();
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 121: {
            if (input.isAtField(FieldNames.y)) {
              if (!input.trySkipNullValue()) {
                y = input.readDouble();
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufTargetCorner clone() {
      return new ProtobufTargetCorner().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufTargetCorner parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufTargetCorner(), data).checkInitialized();
    }

    public static ProtobufTargetCorner parseFrom(final ProtoSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufTargetCorner(), input).checkInitialized();
    }

    public static ProtobufTargetCorner parseFrom(final JsonSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufTargetCorner(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufTargetCorner> getFactory() {
      return ProtobufTargetCornerFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufTargetCorner_descriptor;
    }

    private enum ProtobufTargetCornerFactory implements MessageFactory<ProtobufTargetCorner> {
      INSTANCE;

      @Override
      public ProtobufTargetCorner create() {
        return ProtobufTargetCorner.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName x = FieldName.forField("x");

      static final FieldName y = FieldName.forField("y");
    }
  }

  public static final class ProtobufPNPResult extends ProtoMessage<ProtobufPNPResult> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private double bestReprojErr;

    private double altReprojErr;

    private double ambiguity;

    private final ProtobufTransform3d best = ProtobufTransform3d.newInstance();

    private final ProtobufTransform3d alt = ProtobufTransform3d.newInstance();

    private ProtobufPNPResult() {
    }

    public static ProtobufPNPResult newInstance() {
      return new ProtobufPNPResult();
    }

    public boolean hasBestReprojErr() {
      return (bitField0_ & 0x00000004) != 0;
    }

    public ProtobufPNPResult clearBestReprojErr() {
      bitField0_ &= ~0x00000004;
      bestReprojErr = 0D;
      return this;
    }

    public double getBestReprojErr() {
      return bestReprojErr;
    }

    public ProtobufPNPResult setBestReprojErr(final double value) {
      bitField0_ |= 0x00000004;
      bestReprojErr = value;
      return this;
    }

    public boolean hasAltReprojErr() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufPNPResult clearAltReprojErr() {
      bitField0_ &= ~0x00000001;
      altReprojErr = 0D;
      return this;
    }

    public double getAltReprojErr() {
      return altReprojErr;
    }

    public ProtobufPNPResult setAltReprojErr(final double value) {
      bitField0_ |= 0x00000001;
      altReprojErr = value;
      return this;
    }

    public boolean hasAmbiguity() {
      return (bitField0_ & 0x00000008) != 0;
    }

    public ProtobufPNPResult clearAmbiguity() {
      bitField0_ &= ~0x00000008;
      ambiguity = 0D;
      return this;
    }

    public double getAmbiguity() {
      return ambiguity;
    }

    public ProtobufPNPResult setAmbiguity(final double value) {
      bitField0_ |= 0x00000008;
      ambiguity = value;
      return this;
    }

    public boolean hasBest() {
      return (bitField0_ & 0x00000010) != 0;
    }

    public ProtobufPNPResult clearBest() {
      bitField0_ &= ~0x00000010;
      best.clear();
      return this;
    }

    public ProtobufTransform3d getBest() {
      return best;
    }

    public ProtobufTransform3d getMutableBest() {
      bitField0_ |= 0x00000010;
      return best;
    }

    public ProtobufPNPResult setBest(final ProtobufTransform3d value) {
      bitField0_ |= 0x00000010;
      best.copyFrom(value);
      return this;
    }

    public boolean hasAlt() {
      return (bitField0_ & 0x00000002) != 0;
    }

    public ProtobufPNPResult clearAlt() {
      bitField0_ &= ~0x00000002;
      alt.clear();
      return this;
    }

    public ProtobufTransform3d getAlt() {
      return alt;
    }

    public ProtobufTransform3d getMutableAlt() {
      bitField0_ |= 0x00000002;
      return alt;
    }

    public ProtobufPNPResult setAlt(final ProtobufTransform3d value) {
      bitField0_ |= 0x00000002;
      alt.copyFrom(value);
      return this;
    }

    @Override
    public ProtobufPNPResult copyFrom(final ProtobufPNPResult other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        bestReprojErr = other.bestReprojErr;
        altReprojErr = other.altReprojErr;
        ambiguity = other.ambiguity;
        best.copyFrom(other.best);
        alt.copyFrom(other.alt);
      }
      return this;
    }

    @Override
    public ProtobufPNPResult mergeFrom(final ProtobufPNPResult other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasBestReprojErr()) {
        setBestReprojErr(other.bestReprojErr);
      }
      if (other.hasAltReprojErr()) {
        setAltReprojErr(other.altReprojErr);
      }
      if (other.hasAmbiguity()) {
        setAmbiguity(other.ambiguity);
      }
      if (other.hasBest()) {
        getMutableBest().mergeFrom(other.best);
      }
      if (other.hasAlt()) {
        getMutableAlt().mergeFrom(other.alt);
      }
      return this;
    }

    @Override
    public ProtobufPNPResult clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      bestReprojErr = 0D;
      altReprojErr = 0D;
      ambiguity = 0D;
      best.clear();
      alt.clear();
      return this;
    }

    @Override
    public ProtobufPNPResult clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      best.clearQuick();
      alt.clearQuick();
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufPNPResult)) {
        return false;
      }
      ProtobufPNPResult other = (ProtobufPNPResult) o;
      return bitField0_ == other.bitField0_
        && (!hasBestReprojErr() || ProtoUtil.isEqual(bestReprojErr, other.bestReprojErr))
        && (!hasAltReprojErr() || ProtoUtil.isEqual(altReprojErr, other.altReprojErr))
        && (!hasAmbiguity() || ProtoUtil.isEqual(ambiguity, other.ambiguity))
        && (!hasBest() || best.equals(other.best))
        && (!hasAlt() || alt.equals(other.alt));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeRawByte((byte) 25);
        output.writeDoubleNoTag(bestReprojErr);
      }
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 41);
        output.writeDoubleNoTag(altReprojErr);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeRawByte((byte) 49);
        output.writeDoubleNoTag(ambiguity);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeRawByte((byte) 18);
        output.writeMessageNoTag(best);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRawByte((byte) 34);
        output.writeMessageNoTag(alt);
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000004) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000001) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000008) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000010) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(best);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(alt);
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufPNPResult mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 25: {

            bestReprojErr = input.readDouble();
            bitField0_ |= 0x00000004;
            tag = input.readTag();
            if (tag != 41) {
              break;
            }
          }
          case 41: {

            altReprojErr = input.readDouble();
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 49) {
              break;
            }
          }
          case 49: {

            ambiguity = input.readDouble();
            bitField0_ |= 0x00000008;
            tag = input.readTag();
            if (tag != 18) {
              break;
            }
          }
          case 18: {

            input.readMessage(best);
            bitField0_ |= 0x00000010;
            tag = input.readTag();
            if (tag != 34) {
              break;
            }
          }
          case 34: {

            input.readMessage(alt);
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeDouble(FieldNames.bestReprojErr, bestReprojErr);
      }
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeDouble(FieldNames.altReprojErr, altReprojErr);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeDouble(FieldNames.ambiguity, ambiguity);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeMessage(FieldNames.best, best);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeMessage(FieldNames.alt, alt);
      }
      output.endObject();
    }

    @Override
    public ProtobufPNPResult mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case 1385456049:
          case 1893923313: {
            if (input.isAtField(FieldNames.bestReprojErr)) {
              if (!input.trySkipNullValue()) {
                bestReprojErr = input.readDouble();
                bitField0_ |= 0x00000004;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -748393588:
          case -36177652: {
            if (input.isAtField(FieldNames.altReprojErr)) {
              if (!input.trySkipNullValue()) {
                altReprojErr = input.readDouble();
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1644162925: {
            if (input.isAtField(FieldNames.ambiguity)) {
              if (!input.trySkipNullValue()) {
                ambiguity = input.readDouble();
                bitField0_ |= 0x00000008;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 3020260: {
            if (input.isAtField(FieldNames.best)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(best);
                bitField0_ |= 0x00000010;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 96681: {
            if (input.isAtField(FieldNames.alt)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(alt);
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufPNPResult clone() {
      return new ProtobufPNPResult().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufPNPResult parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufPNPResult(), data).checkInitialized();
    }

    public static ProtobufPNPResult parseFrom(final ProtoSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufPNPResult(), input).checkInitialized();
    }

    public static ProtobufPNPResult parseFrom(final JsonSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufPNPResult(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufPNPResult> getFactory() {
      return ProtobufPNPResultFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufPNPResult_descriptor;
    }

    private enum ProtobufPNPResultFactory implements MessageFactory<ProtobufPNPResult> {
      INSTANCE;

      @Override
      public ProtobufPNPResult create() {
        return ProtobufPNPResult.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName bestReprojErr = FieldName.forField("bestReprojErr", "best_reproj_err");

      static final FieldName altReprojErr = FieldName.forField("altReprojErr", "alt_reproj_err");

      static final FieldName ambiguity = FieldName.forField("ambiguity");

      static final FieldName best = FieldName.forField("best");

      static final FieldName alt = FieldName.forField("alt");
    }
  }

  public static final class ProtobufMultiTargetPNPResult extends ProtoMessage<ProtobufMultiTargetPNPResult> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private final ProtobufPNPResult estimatedPose = ProtobufPNPResult.newInstance();

    private final RepeatedInt fiducialIdsUsed = RepeatedInt.newEmptyInstance();

    private ProtobufMultiTargetPNPResult() {
    }

    public static ProtobufMultiTargetPNPResult newInstance() {
      return new ProtobufMultiTargetPNPResult();
    }

    public boolean hasEstimatedPose() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufMultiTargetPNPResult clearEstimatedPose() {
      bitField0_ &= ~0x00000001;
      estimatedPose.clear();
      return this;
    }

    public ProtobufPNPResult getEstimatedPose() {
      return estimatedPose;
    }

    public ProtobufPNPResult getMutableEstimatedPose() {
      bitField0_ |= 0x00000001;
      return estimatedPose;
    }

    public ProtobufMultiTargetPNPResult setEstimatedPose(final ProtobufPNPResult value) {
      bitField0_ |= 0x00000001;
      estimatedPose.copyFrom(value);
      return this;
    }

    public boolean hasFiducialIdsUsed() {
      return (bitField0_ & 0x00000002) != 0;
    }

    public ProtobufMultiTargetPNPResult clearFiducialIdsUsed() {
      bitField0_ &= ~0x00000002;
      fiducialIdsUsed.clear();
      return this;
    }

    public RepeatedInt getFiducialIdsUsed() {
      return fiducialIdsUsed;
    }

    public RepeatedInt getMutableFiducialIdsUsed() {
      bitField0_ |= 0x00000002;
      return fiducialIdsUsed;
    }

    public ProtobufMultiTargetPNPResult addFiducialIdsUsed(final int value) {
      bitField0_ |= 0x00000002;
      fiducialIdsUsed.add(value);
      return this;
    }

    public ProtobufMultiTargetPNPResult addAllFiducialIdsUsed(final int... values) {
      bitField0_ |= 0x00000002;
      fiducialIdsUsed.addAll(values);
      return this;
    }

    @Override
    public ProtobufMultiTargetPNPResult copyFrom(final ProtobufMultiTargetPNPResult other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        estimatedPose.copyFrom(other.estimatedPose);
        fiducialIdsUsed.copyFrom(other.fiducialIdsUsed);
      }
      return this;
    }

    @Override
    public ProtobufMultiTargetPNPResult mergeFrom(final ProtobufMultiTargetPNPResult other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasEstimatedPose()) {
        getMutableEstimatedPose().mergeFrom(other.estimatedPose);
      }
      if (other.hasFiducialIdsUsed()) {
        getMutableFiducialIdsUsed().addAll(other.fiducialIdsUsed);
      }
      return this;
    }

    @Override
    public ProtobufMultiTargetPNPResult clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      estimatedPose.clear();
      fiducialIdsUsed.clear();
      return this;
    }

    @Override
    public ProtobufMultiTargetPNPResult clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      estimatedPose.clearQuick();
      fiducialIdsUsed.clear();
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufMultiTargetPNPResult)) {
        return false;
      }
      ProtobufMultiTargetPNPResult other = (ProtobufMultiTargetPNPResult) o;
      return bitField0_ == other.bitField0_
        && (!hasEstimatedPose() || estimatedPose.equals(other.estimatedPose))
        && (!hasFiducialIdsUsed() || fiducialIdsUsed.equals(other.fiducialIdsUsed));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 10);
        output.writeMessageNoTag(estimatedPose);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        for (int i = 0; i < fiducialIdsUsed.length(); i++) {
          output.writeRawByte((byte) 16);
          output.writeInt32NoTag(fiducialIdsUsed.array()[i]);
        }
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000001) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(estimatedPose);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        size += (1 * fiducialIdsUsed.length()) + ProtoSink.computeRepeatedInt32SizeNoTag(fiducialIdsUsed);
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufMultiTargetPNPResult mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 10: {

            input.readMessage(estimatedPose);
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 18) {
              break;
            }
          }
          case 18: {

            input.readPackedInt32(fiducialIdsUsed, tag);
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
          case 16: {

            tag = input.readRepeatedInt32(fiducialIdsUsed, tag);
            bitField0_ |= 0x00000002;
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeMessage(FieldNames.estimatedPose, estimatedPose);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRepeatedInt32(FieldNames.fiducialIdsUsed, fiducialIdsUsed);
      }
      output.endObject();
    }

    @Override
    public ProtobufMultiTargetPNPResult mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case 1611140845:
          case -1580362060: {
            if (input.isAtField(FieldNames.estimatedPose)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(estimatedPose);
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1358357200:
          case -283141570: {
            if (input.isAtField(FieldNames.fiducialIdsUsed)) {
              if (!input.trySkipNullValue()) {
                input.readRepeatedInt32(fiducialIdsUsed);
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufMultiTargetPNPResult clone() {
      return new ProtobufMultiTargetPNPResult().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufMultiTargetPNPResult parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufMultiTargetPNPResult(), data).checkInitialized();
    }

    public static ProtobufMultiTargetPNPResult parseFrom(final ProtoSource input) throws
        IOException {
      return ProtoMessage.mergeFrom(new ProtobufMultiTargetPNPResult(), input).checkInitialized();
    }

    public static ProtobufMultiTargetPNPResult parseFrom(final JsonSource input) throws
        IOException {
      return ProtoMessage.mergeFrom(new ProtobufMultiTargetPNPResult(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufMultiTargetPNPResult> getFactory() {
      return ProtobufMultiTargetPNPResultFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufMultiTargetPNPResult_descriptor;
    }

    private enum ProtobufMultiTargetPNPResultFactory implements MessageFactory<ProtobufMultiTargetPNPResult> {
      INSTANCE;

      @Override
      public ProtobufMultiTargetPNPResult create() {
        return ProtobufMultiTargetPNPResult.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName estimatedPose = FieldName.forField("estimatedPose", "estimated_pose");

      static final FieldName fiducialIdsUsed = FieldName.forField("fiducialIdsUsed", "fiducial_ids_used");
    }
  }

  public static final class ProtobufPhotonTrackedTarget extends ProtoMessage<ProtobufPhotonTrackedTarget> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private double yaw;

    private double pitch;

    private double area;

    private double skew;

    private double poseAmbiguity;

    private float objDetectionConf;

    private int fiducialId;

    private int objDetectionId;

    private final ProtobufTransform3d bestCameraToTarget = ProtobufTransform3d.newInstance();

    private final ProtobufTransform3d altCameraToTarget = ProtobufTransform3d.newInstance();

    private final RepeatedMessage<ProtobufTargetCorner> minAreaRectCorners = RepeatedMessage.newEmptyInstance(ProtobufTargetCorner.getFactory());

    private final RepeatedMessage<ProtobufTargetCorner> detectedCorners = RepeatedMessage.newEmptyInstance(ProtobufTargetCorner.getFactory());

    private ProtobufPhotonTrackedTarget() {
    }

    public static ProtobufPhotonTrackedTarget newInstance() {
      return new ProtobufPhotonTrackedTarget();
    }

    public boolean hasYaw() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufPhotonTrackedTarget clearYaw() {
      bitField0_ &= ~0x00000001;
      yaw = 0D;
      return this;
    }

    public double getYaw() {
      return yaw;
    }

    public ProtobufPhotonTrackedTarget setYaw(final double value) {
      bitField0_ |= 0x00000001;
      yaw = value;
      return this;
    }

    public boolean hasPitch() {
      return (bitField0_ & 0x00000002) != 0;
    }

    public ProtobufPhotonTrackedTarget clearPitch() {
      bitField0_ &= ~0x00000002;
      pitch = 0D;
      return this;
    }

    public double getPitch() {
      return pitch;
    }

    public ProtobufPhotonTrackedTarget setPitch(final double value) {
      bitField0_ |= 0x00000002;
      pitch = value;
      return this;
    }

    public boolean hasArea() {
      return (bitField0_ & 0x00000004) != 0;
    }

    public ProtobufPhotonTrackedTarget clearArea() {
      bitField0_ &= ~0x00000004;
      area = 0D;
      return this;
    }

    public double getArea() {
      return area;
    }

    public ProtobufPhotonTrackedTarget setArea(final double value) {
      bitField0_ |= 0x00000004;
      area = value;
      return this;
    }

    public boolean hasSkew() {
      return (bitField0_ & 0x00000008) != 0;
    }

    public ProtobufPhotonTrackedTarget clearSkew() {
      bitField0_ &= ~0x00000008;
      skew = 0D;
      return this;
    }

    public double getSkew() {
      return skew;
    }

    public ProtobufPhotonTrackedTarget setSkew(final double value) {
      bitField0_ |= 0x00000008;
      skew = value;
      return this;
    }

    public boolean hasPoseAmbiguity() {
      return (bitField0_ & 0x00000010) != 0;
    }

    public ProtobufPhotonTrackedTarget clearPoseAmbiguity() {
      bitField0_ &= ~0x00000010;
      poseAmbiguity = 0D;
      return this;
    }

    public double getPoseAmbiguity() {
      return poseAmbiguity;
    }

    public ProtobufPhotonTrackedTarget setPoseAmbiguity(final double value) {
      bitField0_ |= 0x00000010;
      poseAmbiguity = value;
      return this;
    }

    public boolean hasObjDetectionConf() {
      return (bitField0_ & 0x00000020) != 0;
    }

    public ProtobufPhotonTrackedTarget clearObjDetectionConf() {
      bitField0_ &= ~0x00000020;
      objDetectionConf = 0F;
      return this;
    }

    public float getObjDetectionConf() {
      return objDetectionConf;
    }

    public ProtobufPhotonTrackedTarget setObjDetectionConf(final float value) {
      bitField0_ |= 0x00000020;
      objDetectionConf = value;
      return this;
    }

    public boolean hasFiducialId() {
      return (bitField0_ & 0x00000040) != 0;
    }

    public ProtobufPhotonTrackedTarget clearFiducialId() {
      bitField0_ &= ~0x00000040;
      fiducialId = 0;
      return this;
    }

    public int getFiducialId() {
      return fiducialId;
    }

    public ProtobufPhotonTrackedTarget setFiducialId(final int value) {
      bitField0_ |= 0x00000040;
      fiducialId = value;
      return this;
    }

    public boolean hasObjDetectionId() {
      return (bitField0_ & 0x00000080) != 0;
    }

    public ProtobufPhotonTrackedTarget clearObjDetectionId() {
      bitField0_ &= ~0x00000080;
      objDetectionId = 0;
      return this;
    }

    public int getObjDetectionId() {
      return objDetectionId;
    }

    public ProtobufPhotonTrackedTarget setObjDetectionId(final int value) {
      bitField0_ |= 0x00000080;
      objDetectionId = value;
      return this;
    }

    public boolean hasBestCameraToTarget() {
      return (bitField0_ & 0x00000100) != 0;
    }

    public ProtobufPhotonTrackedTarget clearBestCameraToTarget() {
      bitField0_ &= ~0x00000100;
      bestCameraToTarget.clear();
      return this;
    }

    public ProtobufTransform3d getBestCameraToTarget() {
      return bestCameraToTarget;
    }

    public ProtobufTransform3d getMutableBestCameraToTarget() {
      bitField0_ |= 0x00000100;
      return bestCameraToTarget;
    }

    public ProtobufPhotonTrackedTarget setBestCameraToTarget(final ProtobufTransform3d value) {
      bitField0_ |= 0x00000100;
      bestCameraToTarget.copyFrom(value);
      return this;
    }

    public boolean hasAltCameraToTarget() {
      return (bitField0_ & 0x00000200) != 0;
    }

    public ProtobufPhotonTrackedTarget clearAltCameraToTarget() {
      bitField0_ &= ~0x00000200;
      altCameraToTarget.clear();
      return this;
    }

    public ProtobufTransform3d getAltCameraToTarget() {
      return altCameraToTarget;
    }

    public ProtobufTransform3d getMutableAltCameraToTarget() {
      bitField0_ |= 0x00000200;
      return altCameraToTarget;
    }

    public ProtobufPhotonTrackedTarget setAltCameraToTarget(final ProtobufTransform3d value) {
      bitField0_ |= 0x00000200;
      altCameraToTarget.copyFrom(value);
      return this;
    }

    public boolean hasMinAreaRectCorners() {
      return (bitField0_ & 0x00000400) != 0;
    }

    public ProtobufPhotonTrackedTarget clearMinAreaRectCorners() {
      bitField0_ &= ~0x00000400;
      minAreaRectCorners.clear();
      return this;
    }

    public RepeatedMessage<ProtobufTargetCorner> getMinAreaRectCorners() {
      return minAreaRectCorners;
    }

    public RepeatedMessage<ProtobufTargetCorner> getMutableMinAreaRectCorners() {
      bitField0_ |= 0x00000400;
      return minAreaRectCorners;
    }

    public ProtobufPhotonTrackedTarget addMinAreaRectCorners(final ProtobufTargetCorner value) {
      bitField0_ |= 0x00000400;
      minAreaRectCorners.add(value);
      return this;
    }

    public ProtobufPhotonTrackedTarget addAllMinAreaRectCorners(
        final ProtobufTargetCorner... values) {
      bitField0_ |= 0x00000400;
      minAreaRectCorners.addAll(values);
      return this;
    }

    public boolean hasDetectedCorners() {
      return (bitField0_ & 0x00000800) != 0;
    }

    public ProtobufPhotonTrackedTarget clearDetectedCorners() {
      bitField0_ &= ~0x00000800;
      detectedCorners.clear();
      return this;
    }

    public RepeatedMessage<ProtobufTargetCorner> getDetectedCorners() {
      return detectedCorners;
    }

    public RepeatedMessage<ProtobufTargetCorner> getMutableDetectedCorners() {
      bitField0_ |= 0x00000800;
      return detectedCorners;
    }

    public ProtobufPhotonTrackedTarget addDetectedCorners(final ProtobufTargetCorner value) {
      bitField0_ |= 0x00000800;
      detectedCorners.add(value);
      return this;
    }

    public ProtobufPhotonTrackedTarget addAllDetectedCorners(final ProtobufTargetCorner... values) {
      bitField0_ |= 0x00000800;
      detectedCorners.addAll(values);
      return this;
    }

    @Override
    public ProtobufPhotonTrackedTarget copyFrom(final ProtobufPhotonTrackedTarget other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        yaw = other.yaw;
        pitch = other.pitch;
        area = other.area;
        skew = other.skew;
        poseAmbiguity = other.poseAmbiguity;
        objDetectionConf = other.objDetectionConf;
        fiducialId = other.fiducialId;
        objDetectionId = other.objDetectionId;
        bestCameraToTarget.copyFrom(other.bestCameraToTarget);
        altCameraToTarget.copyFrom(other.altCameraToTarget);
        minAreaRectCorners.copyFrom(other.minAreaRectCorners);
        detectedCorners.copyFrom(other.detectedCorners);
      }
      return this;
    }

    @Override
    public ProtobufPhotonTrackedTarget mergeFrom(final ProtobufPhotonTrackedTarget other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasYaw()) {
        setYaw(other.yaw);
      }
      if (other.hasPitch()) {
        setPitch(other.pitch);
      }
      if (other.hasArea()) {
        setArea(other.area);
      }
      if (other.hasSkew()) {
        setSkew(other.skew);
      }
      if (other.hasPoseAmbiguity()) {
        setPoseAmbiguity(other.poseAmbiguity);
      }
      if (other.hasObjDetectionConf()) {
        setObjDetectionConf(other.objDetectionConf);
      }
      if (other.hasFiducialId()) {
        setFiducialId(other.fiducialId);
      }
      if (other.hasObjDetectionId()) {
        setObjDetectionId(other.objDetectionId);
      }
      if (other.hasBestCameraToTarget()) {
        getMutableBestCameraToTarget().mergeFrom(other.bestCameraToTarget);
      }
      if (other.hasAltCameraToTarget()) {
        getMutableAltCameraToTarget().mergeFrom(other.altCameraToTarget);
      }
      if (other.hasMinAreaRectCorners()) {
        getMutableMinAreaRectCorners().addAll(other.minAreaRectCorners);
      }
      if (other.hasDetectedCorners()) {
        getMutableDetectedCorners().addAll(other.detectedCorners);
      }
      return this;
    }

    @Override
    public ProtobufPhotonTrackedTarget clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      yaw = 0D;
      pitch = 0D;
      area = 0D;
      skew = 0D;
      poseAmbiguity = 0D;
      objDetectionConf = 0F;
      fiducialId = 0;
      objDetectionId = 0;
      bestCameraToTarget.clear();
      altCameraToTarget.clear();
      minAreaRectCorners.clear();
      detectedCorners.clear();
      return this;
    }

    @Override
    public ProtobufPhotonTrackedTarget clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      bestCameraToTarget.clearQuick();
      altCameraToTarget.clearQuick();
      minAreaRectCorners.clearQuick();
      detectedCorners.clearQuick();
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufPhotonTrackedTarget)) {
        return false;
      }
      ProtobufPhotonTrackedTarget other = (ProtobufPhotonTrackedTarget) o;
      return bitField0_ == other.bitField0_
        && (!hasYaw() || ProtoUtil.isEqual(yaw, other.yaw))
        && (!hasPitch() || ProtoUtil.isEqual(pitch, other.pitch))
        && (!hasArea() || ProtoUtil.isEqual(area, other.area))
        && (!hasSkew() || ProtoUtil.isEqual(skew, other.skew))
        && (!hasPoseAmbiguity() || ProtoUtil.isEqual(poseAmbiguity, other.poseAmbiguity))
        && (!hasObjDetectionConf() || ProtoUtil.isEqual(objDetectionConf, other.objDetectionConf))
        && (!hasFiducialId() || fiducialId == other.fiducialId)
        && (!hasObjDetectionId() || objDetectionId == other.objDetectionId)
        && (!hasBestCameraToTarget() || bestCameraToTarget.equals(other.bestCameraToTarget))
        && (!hasAltCameraToTarget() || altCameraToTarget.equals(other.altCameraToTarget))
        && (!hasMinAreaRectCorners() || minAreaRectCorners.equals(other.minAreaRectCorners))
        && (!hasDetectedCorners() || detectedCorners.equals(other.detectedCorners));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 9);
        output.writeDoubleNoTag(yaw);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRawByte((byte) 17);
        output.writeDoubleNoTag(pitch);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeRawByte((byte) 25);
        output.writeDoubleNoTag(area);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeRawByte((byte) 33);
        output.writeDoubleNoTag(skew);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeRawByte((byte) 65);
        output.writeDoubleNoTag(poseAmbiguity);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeRawByte((byte) 101);
        output.writeFloatNoTag(objDetectionConf);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        output.writeRawByte((byte) 40);
        output.writeInt32NoTag(fiducialId);
      }
      if ((bitField0_ & 0x00000080) != 0) {
        output.writeRawByte((byte) 88);
        output.writeInt32NoTag(objDetectionId);
      }
      if ((bitField0_ & 0x00000100) != 0) {
        output.writeRawByte((byte) 50);
        output.writeMessageNoTag(bestCameraToTarget);
      }
      if ((bitField0_ & 0x00000200) != 0) {
        output.writeRawByte((byte) 58);
        output.writeMessageNoTag(altCameraToTarget);
      }
      if ((bitField0_ & 0x00000400) != 0) {
        for (int i = 0; i < minAreaRectCorners.length(); i++) {
          output.writeRawByte((byte) 74);
          output.writeMessageNoTag(minAreaRectCorners.get(i));
        }
      }
      if ((bitField0_ & 0x00000800) != 0) {
        for (int i = 0; i < detectedCorners.length(); i++) {
          output.writeRawByte((byte) 82);
          output.writeMessageNoTag(detectedCorners.get(i));
        }
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000001) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000002) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000004) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000008) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000010) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000020) != 0) {
        size += 5;
      }
      if ((bitField0_ & 0x00000040) != 0) {
        size += 1 + ProtoSink.computeInt32SizeNoTag(fiducialId);
      }
      if ((bitField0_ & 0x00000080) != 0) {
        size += 1 + ProtoSink.computeInt32SizeNoTag(objDetectionId);
      }
      if ((bitField0_ & 0x00000100) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(bestCameraToTarget);
      }
      if ((bitField0_ & 0x00000200) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(altCameraToTarget);
      }
      if ((bitField0_ & 0x00000400) != 0) {
        size += (1 * minAreaRectCorners.length()) + ProtoSink.computeRepeatedMessageSizeNoTag(minAreaRectCorners);
      }
      if ((bitField0_ & 0x00000800) != 0) {
        size += (1 * detectedCorners.length()) + ProtoSink.computeRepeatedMessageSizeNoTag(detectedCorners);
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufPhotonTrackedTarget mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 9: {

            yaw = input.readDouble();
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 17) {
              break;
            }
          }
          case 17: {

            pitch = input.readDouble();
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 25) {
              break;
            }
          }
          case 25: {

            area = input.readDouble();
            bitField0_ |= 0x00000004;
            tag = input.readTag();
            if (tag != 33) {
              break;
            }
          }
          case 33: {

            skew = input.readDouble();
            bitField0_ |= 0x00000008;
            tag = input.readTag();
            if (tag != 65) {
              break;
            }
          }
          case 65: {

            poseAmbiguity = input.readDouble();
            bitField0_ |= 0x00000010;
            tag = input.readTag();
            if (tag != 101) {
              break;
            }
          }
          case 101: {

            objDetectionConf = input.readFloat();
            bitField0_ |= 0x00000020;
            tag = input.readTag();
            if (tag != 40) {
              break;
            }
          }
          case 40: {

            fiducialId = input.readInt32();
            bitField0_ |= 0x00000040;
            tag = input.readTag();
            if (tag != 88) {
              break;
            }
          }
          case 88: {

            objDetectionId = input.readInt32();
            bitField0_ |= 0x00000080;
            tag = input.readTag();
            if (tag != 50) {
              break;
            }
          }
          case 50: {

            input.readMessage(bestCameraToTarget);
            bitField0_ |= 0x00000100;
            tag = input.readTag();
            if (tag != 58) {
              break;
            }
          }
          case 58: {

            input.readMessage(altCameraToTarget);
            bitField0_ |= 0x00000200;
            tag = input.readTag();
            if (tag != 74) {
              break;
            }
          }
          case 74: {

            tag = input.readRepeatedMessage(minAreaRectCorners, tag);
            bitField0_ |= 0x00000400;
            if (tag != 82) {
              break;
            }
          }
          case 82: {

            tag = input.readRepeatedMessage(detectedCorners, tag);
            bitField0_ |= 0x00000800;
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeDouble(FieldNames.yaw, yaw);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeDouble(FieldNames.pitch, pitch);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeDouble(FieldNames.area, area);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeDouble(FieldNames.skew, skew);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeDouble(FieldNames.poseAmbiguity, poseAmbiguity);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeFloat(FieldNames.objDetectionConf, objDetectionConf);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        output.writeInt32(FieldNames.fiducialId, fiducialId);
      }
      if ((bitField0_ & 0x00000080) != 0) {
        output.writeInt32(FieldNames.objDetectionId, objDetectionId);
      }
      if ((bitField0_ & 0x00000100) != 0) {
        output.writeMessage(FieldNames.bestCameraToTarget, bestCameraToTarget);
      }
      if ((bitField0_ & 0x00000200) != 0) {
        output.writeMessage(FieldNames.altCameraToTarget, altCameraToTarget);
      }
      if ((bitField0_ & 0x00000400) != 0) {
        output.writeRepeatedMessage(FieldNames.minAreaRectCorners, minAreaRectCorners);
      }
      if ((bitField0_ & 0x00000800) != 0) {
        output.writeRepeatedMessage(FieldNames.detectedCorners, detectedCorners);
      }
      output.endObject();
    }

    @Override
    public ProtobufPhotonTrackedTarget mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case 119407: {
            if (input.isAtField(FieldNames.yaw)) {
              if (!input.trySkipNullValue()) {
                yaw = input.readDouble();
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 106677056: {
            if (input.isAtField(FieldNames.pitch)) {
              if (!input.trySkipNullValue()) {
                pitch = input.readDouble();
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 3002509: {
            if (input.isAtField(FieldNames.area)) {
              if (!input.trySkipNullValue()) {
                area = input.readDouble();
                bitField0_ |= 0x00000004;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 3532042: {
            if (input.isAtField(FieldNames.skew)) {
              if (!input.trySkipNullValue()) {
                skew = input.readDouble();
                bitField0_ |= 0x00000008;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -863925796:
          case 2015412543: {
            if (input.isAtField(FieldNames.poseAmbiguity)) {
              if (!input.trySkipNullValue()) {
                poseAmbiguity = input.readDouble();
                bitField0_ |= 0x00000010;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -719868014:
          case 1574878438: {
            if (input.isAtField(FieldNames.objDetectionConf)) {
              if (!input.trySkipNullValue()) {
                objDetectionConf = input.readFloat();
                bitField0_ |= 0x00000020;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1788324448:
          case 396538357: {
            if (input.isAtField(FieldNames.fiducialId)) {
              if (!input.trySkipNullValue()) {
                fiducialId = input.readInt32();
                bitField0_ |= 0x00000040;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -966110967:
          case 175940445: {
            if (input.isAtField(FieldNames.objDetectionId)) {
              if (!input.trySkipNullValue()) {
                objDetectionId = input.readInt32();
                bitField0_ |= 0x00000080;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 832264501:
          case 1280922678: {
            if (input.isAtField(FieldNames.bestCameraToTarget)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(bestCameraToTarget);
                bitField0_ |= 0x00000100;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -2078392262:
          case 1000035089: {
            if (input.isAtField(FieldNames.altCameraToTarget)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(altCameraToTarget);
                bitField0_ |= 0x00000200;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 886128315:
          case -694043864: {
            if (input.isAtField(FieldNames.minAreaRectCorners)) {
              if (!input.trySkipNullValue()) {
                input.readRepeatedMessage(minAreaRectCorners);
                bitField0_ |= 0x00000400;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1199465436:
          case -2059275263: {
            if (input.isAtField(FieldNames.detectedCorners)) {
              if (!input.trySkipNullValue()) {
                input.readRepeatedMessage(detectedCorners);
                bitField0_ |= 0x00000800;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufPhotonTrackedTarget clone() {
      return new ProtobufPhotonTrackedTarget().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufPhotonTrackedTarget parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonTrackedTarget(), data).checkInitialized();
    }

    public static ProtobufPhotonTrackedTarget parseFrom(final ProtoSource input) throws
        IOException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonTrackedTarget(), input).checkInitialized();
    }

    public static ProtobufPhotonTrackedTarget parseFrom(final JsonSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonTrackedTarget(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufPhotonTrackedTarget> getFactory() {
      return ProtobufPhotonTrackedTargetFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufPhotonTrackedTarget_descriptor;
    }

    private enum ProtobufPhotonTrackedTargetFactory implements MessageFactory<ProtobufPhotonTrackedTarget> {
      INSTANCE;

      @Override
      public ProtobufPhotonTrackedTarget create() {
        return ProtobufPhotonTrackedTarget.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName yaw = FieldName.forField("yaw");

      static final FieldName pitch = FieldName.forField("pitch");

      static final FieldName area = FieldName.forField("area");

      static final FieldName skew = FieldName.forField("skew");

      static final FieldName poseAmbiguity = FieldName.forField("poseAmbiguity", "pose_ambiguity");

      static final FieldName objDetectionConf = FieldName.forField("objDetectionConf", "obj_detection_conf");

      static final FieldName fiducialId = FieldName.forField("fiducialId", "fiducial_id");

      static final FieldName objDetectionId = FieldName.forField("objDetectionId", "obj_detection_id");

      static final FieldName bestCameraToTarget = FieldName.forField("bestCameraToTarget", "best_camera_to_target");

      static final FieldName altCameraToTarget = FieldName.forField("altCameraToTarget", "alt_camera_to_target");

      static final FieldName minAreaRectCorners = FieldName.forField("minAreaRectCorners", "min_area_rect_corners");

      static final FieldName detectedCorners = FieldName.forField("detectedCorners", "detected_corners");
    }
  }

  public static final class ProtobufPhotonPipelineResult extends ProtoMessage<ProtobufPhotonPipelineResult> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private double latencyMs;

    private long sequenceId;

    private long captureTimestampNanos;

    private long ntPublishTimestampNanos;

    private long timeSinceLastPongNanos;

    private final ProtobufMultiTargetPNPResult multiTargetResult = ProtobufMultiTargetPNPResult.newInstance();

    private final RepeatedMessage<ProtobufPhotonTrackedTarget> targets = RepeatedMessage.newEmptyInstance(ProtobufPhotonTrackedTarget.getFactory());

    private ProtobufPhotonPipelineResult() {
    }

    public static ProtobufPhotonPipelineResult newInstance() {
      return new ProtobufPhotonPipelineResult();
    }

    @Deprecated
    public boolean hasLatencyMs() {
      return (bitField0_ & 0x00000002) != 0;
    }

    @Deprecated
    public ProtobufPhotonPipelineResult clearLatencyMs() {
      bitField0_ &= ~0x00000002;
      latencyMs = 0D;
      return this;
    }

    @Deprecated
    public double getLatencyMs() {
      return latencyMs;
    }

    @Deprecated
    public ProtobufPhotonPipelineResult setLatencyMs(final double value) {
      bitField0_ |= 0x00000002;
      latencyMs = value;
      return this;
    }

    public boolean hasSequenceId() {
      return (bitField0_ & 0x00000004) != 0;
    }

    public ProtobufPhotonPipelineResult clearSequenceId() {
      bitField0_ &= ~0x00000004;
      sequenceId = 0L;
      return this;
    }

    public long getSequenceId() {
      return sequenceId;
    }

    public ProtobufPhotonPipelineResult setSequenceId(final long value) {
      bitField0_ |= 0x00000004;
      sequenceId = value;
      return this;
    }

    public boolean hasCaptureTimestampNanos() {
      return (bitField0_ & 0x00000008) != 0;
    }

    public ProtobufPhotonPipelineResult clearCaptureTimestampNanos() {
      bitField0_ &= ~0x00000008;
      captureTimestampNanos = 0L;
      return this;
    }

    public long getCaptureTimestampNanos() {
      return captureTimestampNanos;
    }

    public ProtobufPhotonPipelineResult setCaptureTimestampNanos(final long value) {
      bitField0_ |= 0x00000008;
      captureTimestampNanos = value;
      return this;
    }

    public boolean hasNtPublishTimestampNanos() {
      return (bitField0_ & 0x00000010) != 0;
    }

    public ProtobufPhotonPipelineResult clearNtPublishTimestampNanos() {
      bitField0_ &= ~0x00000010;
      ntPublishTimestampNanos = 0L;
      return this;
    }

    public long getNtPublishTimestampNanos() {
      return ntPublishTimestampNanos;
    }

    public ProtobufPhotonPipelineResult setNtPublishTimestampNanos(final long value) {
      bitField0_ |= 0x00000010;
      ntPublishTimestampNanos = value;
      return this;
    }

    public boolean hasTimeSinceLastPongNanos() {
      return (bitField0_ & 0x00000020) != 0;
    }

    public ProtobufPhotonPipelineResult clearTimeSinceLastPongNanos() {
      bitField0_ &= ~0x00000020;
      timeSinceLastPongNanos = 0L;
      return this;
    }

    public long getTimeSinceLastPongNanos() {
      return timeSinceLastPongNanos;
    }

    public ProtobufPhotonPipelineResult setTimeSinceLastPongNanos(final long value) {
      bitField0_ |= 0x00000020;
      timeSinceLastPongNanos = value;
      return this;
    }

    public boolean hasMultiTargetResult() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufPhotonPipelineResult clearMultiTargetResult() {
      bitField0_ &= ~0x00000001;
      multiTargetResult.clear();
      return this;
    }

    public ProtobufMultiTargetPNPResult getMultiTargetResult() {
      return multiTargetResult;
    }

    public ProtobufMultiTargetPNPResult getMutableMultiTargetResult() {
      bitField0_ |= 0x00000001;
      return multiTargetResult;
    }

    public ProtobufPhotonPipelineResult setMultiTargetResult(
        final ProtobufMultiTargetPNPResult value) {
      bitField0_ |= 0x00000001;
      multiTargetResult.copyFrom(value);
      return this;
    }

    public boolean hasTargets() {
      return (bitField0_ & 0x00000040) != 0;
    }

    public ProtobufPhotonPipelineResult clearTargets() {
      bitField0_ &= ~0x00000040;
      targets.clear();
      return this;
    }

    public RepeatedMessage<ProtobufPhotonTrackedTarget> getTargets() {
      return targets;
    }

    public RepeatedMessage<ProtobufPhotonTrackedTarget> getMutableTargets() {
      bitField0_ |= 0x00000040;
      return targets;
    }

    public ProtobufPhotonPipelineResult addTargets(final ProtobufPhotonTrackedTarget value) {
      bitField0_ |= 0x00000040;
      targets.add(value);
      return this;
    }

    public ProtobufPhotonPipelineResult addAllTargets(final ProtobufPhotonTrackedTarget... values) {
      bitField0_ |= 0x00000040;
      targets.addAll(values);
      return this;
    }

    @Override
    public ProtobufPhotonPipelineResult copyFrom(final ProtobufPhotonPipelineResult other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        latencyMs = other.latencyMs;
        sequenceId = other.sequenceId;
        captureTimestampNanos = other.captureTimestampNanos;
        ntPublishTimestampNanos = other.ntPublishTimestampNanos;
        timeSinceLastPongNanos = other.timeSinceLastPongNanos;
        multiTargetResult.copyFrom(other.multiTargetResult);
        targets.copyFrom(other.targets);
      }
      return this;
    }

    @Override
    public ProtobufPhotonPipelineResult mergeFrom(final ProtobufPhotonPipelineResult other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasLatencyMs()) {
        setLatencyMs(other.latencyMs);
      }
      if (other.hasSequenceId()) {
        setSequenceId(other.sequenceId);
      }
      if (other.hasCaptureTimestampNanos()) {
        setCaptureTimestampNanos(other.captureTimestampNanos);
      }
      if (other.hasNtPublishTimestampNanos()) {
        setNtPublishTimestampNanos(other.ntPublishTimestampNanos);
      }
      if (other.hasTimeSinceLastPongNanos()) {
        setTimeSinceLastPongNanos(other.timeSinceLastPongNanos);
      }
      if (other.hasMultiTargetResult()) {
        getMutableMultiTargetResult().mergeFrom(other.multiTargetResult);
      }
      if (other.hasTargets()) {
        getMutableTargets().addAll(other.targets);
      }
      return this;
    }

    @Override
    public ProtobufPhotonPipelineResult clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      latencyMs = 0D;
      sequenceId = 0L;
      captureTimestampNanos = 0L;
      ntPublishTimestampNanos = 0L;
      timeSinceLastPongNanos = 0L;
      multiTargetResult.clear();
      targets.clear();
      return this;
    }

    @Override
    public ProtobufPhotonPipelineResult clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      multiTargetResult.clearQuick();
      targets.clearQuick();
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufPhotonPipelineResult)) {
        return false;
      }
      ProtobufPhotonPipelineResult other = (ProtobufPhotonPipelineResult) o;
      return bitField0_ == other.bitField0_
        && (!hasLatencyMs() || ProtoUtil.isEqual(latencyMs, other.latencyMs))
        && (!hasSequenceId() || sequenceId == other.sequenceId)
        && (!hasCaptureTimestampNanos() || captureTimestampNanos == other.captureTimestampNanos)
        && (!hasNtPublishTimestampNanos() || ntPublishTimestampNanos == other.ntPublishTimestampNanos)
        && (!hasTimeSinceLastPongNanos() || timeSinceLastPongNanos == other.timeSinceLastPongNanos)
        && (!hasMultiTargetResult() || multiTargetResult.equals(other.multiTargetResult))
        && (!hasTargets() || targets.equals(other.targets));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRawByte((byte) 9);
        output.writeDoubleNoTag(latencyMs);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeRawByte((byte) 32);
        output.writeInt64NoTag(sequenceId);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeRawByte((byte) 40);
        output.writeInt64NoTag(captureTimestampNanos);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeRawByte((byte) 48);
        output.writeInt64NoTag(ntPublishTimestampNanos);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeRawByte((byte) 56);
        output.writeInt64NoTag(timeSinceLastPongNanos);
      }
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 26);
        output.writeMessageNoTag(multiTargetResult);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        for (int i = 0; i < targets.length(); i++) {
          output.writeRawByte((byte) 18);
          output.writeMessageNoTag(targets.get(i));
        }
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000002) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000004) != 0) {
        size += 1 + ProtoSink.computeInt64SizeNoTag(sequenceId);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        size += 1 + ProtoSink.computeInt64SizeNoTag(captureTimestampNanos);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        size += 1 + ProtoSink.computeInt64SizeNoTag(ntPublishTimestampNanos);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        size += 1 + ProtoSink.computeInt64SizeNoTag(timeSinceLastPongNanos);
      }
      if ((bitField0_ & 0x00000001) != 0) {
        size += 1 + ProtoSink.computeMessageSizeNoTag(multiTargetResult);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        size += (1 * targets.length()) + ProtoSink.computeRepeatedMessageSizeNoTag(targets);
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufPhotonPipelineResult mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 9: {

            latencyMs = input.readDouble();
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 32) {
              break;
            }
          }
          case 32: {

            sequenceId = input.readInt64();
            bitField0_ |= 0x00000004;
            tag = input.readTag();
            if (tag != 40) {
              break;
            }
          }
          case 40: {

            captureTimestampNanos = input.readInt64();
            bitField0_ |= 0x00000008;
            tag = input.readTag();
            if (tag != 48) {
              break;
            }
          }
          case 48: {

            ntPublishTimestampNanos = input.readInt64();
            bitField0_ |= 0x00000010;
            tag = input.readTag();
            if (tag != 56) {
              break;
            }
          }
          case 56: {

            timeSinceLastPongNanos = input.readInt64();
            bitField0_ |= 0x00000020;
            tag = input.readTag();
            if (tag != 26) {
              break;
            }
          }
          case 26: {

            input.readMessage(multiTargetResult);
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 18) {
              break;
            }
          }
          case 18: {

            tag = input.readRepeatedMessage(targets, tag);
            bitField0_ |= 0x00000040;
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeDouble(FieldNames.latencyMs, latencyMs);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeInt64(FieldNames.sequenceId, sequenceId);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeInt64(FieldNames.captureTimestampNanos, captureTimestampNanos);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeInt64(FieldNames.ntPublishTimestampNanos, ntPublishTimestampNanos);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeInt64(FieldNames.timeSinceLastPongNanos, timeSinceLastPongNanos);
      }
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeMessage(FieldNames.multiTargetResult, multiTargetResult);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        output.writeRepeatedMessage(FieldNames.targets, targets);
      }
      output.endObject();
    }

    @Override
    public ProtobufPhotonPipelineResult mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case -1810231484:
          case -282583929: {
            if (input.isAtField(FieldNames.latencyMs)) {
              if (!input.trySkipNullValue()) {
                latencyMs = input.readDouble();
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -164522820:
          case -805218727: {
            if (input.isAtField(FieldNames.sequenceId)) {
              if (!input.trySkipNullValue()) {
                sequenceId = input.readInt64();
                bitField0_ |= 0x00000004;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -73834065:
          case -297955107: {
            if (input.isAtField(FieldNames.captureTimestampNanos)) {
              if (!input.trySkipNullValue()) {
                captureTimestampNanos = input.readInt64();
                bitField0_ |= 0x00000008;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1105617518:
          case -1875618515: {
            if (input.isAtField(FieldNames.ntPublishTimestampNanos)) {
              if (!input.trySkipNullValue()) {
                ntPublishTimestampNanos = input.readInt64();
                bitField0_ |= 0x00000010;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1713486396:
          case 1063176074: {
            if (input.isAtField(FieldNames.timeSinceLastPongNanos)) {
              if (!input.trySkipNullValue()) {
                timeSinceLastPongNanos = input.readInt64();
                bitField0_ |= 0x00000020;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1809256679:
          case -501273083: {
            if (input.isAtField(FieldNames.multiTargetResult)) {
              if (!input.trySkipNullValue()) {
                input.readMessage(multiTargetResult);
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1538277118: {
            if (input.isAtField(FieldNames.targets)) {
              if (!input.trySkipNullValue()) {
                input.readRepeatedMessage(targets);
                bitField0_ |= 0x00000040;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufPhotonPipelineResult clone() {
      return new ProtobufPhotonPipelineResult().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufPhotonPipelineResult parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonPipelineResult(), data).checkInitialized();
    }

    public static ProtobufPhotonPipelineResult parseFrom(final ProtoSource input) throws
        IOException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonPipelineResult(), input).checkInitialized();
    }

    public static ProtobufPhotonPipelineResult parseFrom(final JsonSource input) throws
        IOException {
      return ProtoMessage.mergeFrom(new ProtobufPhotonPipelineResult(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufPhotonPipelineResult> getFactory() {
      return ProtobufPhotonPipelineResultFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufPhotonPipelineResult_descriptor;
    }

    private enum ProtobufPhotonPipelineResultFactory implements MessageFactory<ProtobufPhotonPipelineResult> {
      INSTANCE;

      @Override
      public ProtobufPhotonPipelineResult create() {
        return ProtobufPhotonPipelineResult.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName latencyMs = FieldName.forField("latencyMs", "latency_ms");

      static final FieldName sequenceId = FieldName.forField("sequenceId", "sequence_id");

      static final FieldName captureTimestampNanos = FieldName.forField("captureTimestampNanos", "capture_timestamp_nanos");

      static final FieldName ntPublishTimestampNanos = FieldName.forField("ntPublishTimestampNanos", "nt_publish_timestamp_nanos");

      static final FieldName timeSinceLastPongNanos = FieldName.forField("timeSinceLastPongNanos", "time_since_last_pong_nanos");

      static final FieldName multiTargetResult = FieldName.forField("multiTargetResult", "multi_target_result");

      static final FieldName targets = FieldName.forField("targets");
    }
  }

  public static final class ProtobufDeviceMetrics extends ProtoMessage<ProtobufDeviceMetrics> implements Cloneable {
    private static final long serialVersionUID = 0L;

    private double cpuTemp;

    private double cpuUtil;

    private double ramMem;

    private double ramUtil;

    private double gpuMem;

    private double gpuMemUtil;

    private double diskUtilPct;

    private double uptime;

    private double sentBitRate;

    private double recvBitRate;

    private double diskUsableSpace;

    private final Utf8String cpuThr = Utf8String.newEmptyInstance();

    private final Utf8String ipAddress = Utf8String.newEmptyInstance();

    private final RepeatedDouble npuUsage = RepeatedDouble.newEmptyInstance();

    private ProtobufDeviceMetrics() {
    }

    public static ProtobufDeviceMetrics newInstance() {
      return new ProtobufDeviceMetrics();
    }

    public boolean hasCpuTemp() {
      return (bitField0_ & 0x00000001) != 0;
    }

    public ProtobufDeviceMetrics clearCpuTemp() {
      bitField0_ &= ~0x00000001;
      cpuTemp = 0D;
      return this;
    }

    public double getCpuTemp() {
      return cpuTemp;
    }

    public ProtobufDeviceMetrics setCpuTemp(final double value) {
      bitField0_ |= 0x00000001;
      cpuTemp = value;
      return this;
    }

    public boolean hasCpuUtil() {
      return (bitField0_ & 0x00000002) != 0;
    }

    public ProtobufDeviceMetrics clearCpuUtil() {
      bitField0_ &= ~0x00000002;
      cpuUtil = 0D;
      return this;
    }

    public double getCpuUtil() {
      return cpuUtil;
    }

    public ProtobufDeviceMetrics setCpuUtil(final double value) {
      bitField0_ |= 0x00000002;
      cpuUtil = value;
      return this;
    }

    public boolean hasRamMem() {
      return (bitField0_ & 0x00000004) != 0;
    }

    public ProtobufDeviceMetrics clearRamMem() {
      bitField0_ &= ~0x00000004;
      ramMem = 0D;
      return this;
    }

    public double getRamMem() {
      return ramMem;
    }

    public ProtobufDeviceMetrics setRamMem(final double value) {
      bitField0_ |= 0x00000004;
      ramMem = value;
      return this;
    }

    public boolean hasRamUtil() {
      return (bitField0_ & 0x00000008) != 0;
    }

    public ProtobufDeviceMetrics clearRamUtil() {
      bitField0_ &= ~0x00000008;
      ramUtil = 0D;
      return this;
    }

    public double getRamUtil() {
      return ramUtil;
    }

    public ProtobufDeviceMetrics setRamUtil(final double value) {
      bitField0_ |= 0x00000008;
      ramUtil = value;
      return this;
    }

    public boolean hasGpuMem() {
      return (bitField0_ & 0x00000010) != 0;
    }

    public ProtobufDeviceMetrics clearGpuMem() {
      bitField0_ &= ~0x00000010;
      gpuMem = 0D;
      return this;
    }

    public double getGpuMem() {
      return gpuMem;
    }

    public ProtobufDeviceMetrics setGpuMem(final double value) {
      bitField0_ |= 0x00000010;
      gpuMem = value;
      return this;
    }

    public boolean hasGpuMemUtil() {
      return (bitField0_ & 0x00000020) != 0;
    }

    public ProtobufDeviceMetrics clearGpuMemUtil() {
      bitField0_ &= ~0x00000020;
      gpuMemUtil = 0D;
      return this;
    }

    public double getGpuMemUtil() {
      return gpuMemUtil;
    }

    public ProtobufDeviceMetrics setGpuMemUtil(final double value) {
      bitField0_ |= 0x00000020;
      gpuMemUtil = value;
      return this;
    }

    public boolean hasDiskUtilPct() {
      return (bitField0_ & 0x00000040) != 0;
    }

    public ProtobufDeviceMetrics clearDiskUtilPct() {
      bitField0_ &= ~0x00000040;
      diskUtilPct = 0D;
      return this;
    }

    public double getDiskUtilPct() {
      return diskUtilPct;
    }

    public ProtobufDeviceMetrics setDiskUtilPct(final double value) {
      bitField0_ |= 0x00000040;
      diskUtilPct = value;
      return this;
    }

    public boolean hasUptime() {
      return (bitField0_ & 0x00000080) != 0;
    }

    public ProtobufDeviceMetrics clearUptime() {
      bitField0_ &= ~0x00000080;
      uptime = 0D;
      return this;
    }

    public double getUptime() {
      return uptime;
    }

    public ProtobufDeviceMetrics setUptime(final double value) {
      bitField0_ |= 0x00000080;
      uptime = value;
      return this;
    }

    public boolean hasSentBitRate() {
      return (bitField0_ & 0x00000100) != 0;
    }

    public ProtobufDeviceMetrics clearSentBitRate() {
      bitField0_ &= ~0x00000100;
      sentBitRate = 0D;
      return this;
    }

    public double getSentBitRate() {
      return sentBitRate;
    }

    public ProtobufDeviceMetrics setSentBitRate(final double value) {
      bitField0_ |= 0x00000100;
      sentBitRate = value;
      return this;
    }

    public boolean hasRecvBitRate() {
      return (bitField0_ & 0x00000200) != 0;
    }

    public ProtobufDeviceMetrics clearRecvBitRate() {
      bitField0_ &= ~0x00000200;
      recvBitRate = 0D;
      return this;
    }

    public double getRecvBitRate() {
      return recvBitRate;
    }

    public ProtobufDeviceMetrics setRecvBitRate(final double value) {
      bitField0_ |= 0x00000200;
      recvBitRate = value;
      return this;
    }

    public boolean hasDiskUsableSpace() {
      return (bitField0_ & 0x00000400) != 0;
    }

    public ProtobufDeviceMetrics clearDiskUsableSpace() {
      bitField0_ &= ~0x00000400;
      diskUsableSpace = 0D;
      return this;
    }

    public double getDiskUsableSpace() {
      return diskUsableSpace;
    }

    public ProtobufDeviceMetrics setDiskUsableSpace(final double value) {
      bitField0_ |= 0x00000400;
      diskUsableSpace = value;
      return this;
    }

    public boolean hasCpuThr() {
      return (bitField0_ & 0x00000800) != 0;
    }

    public ProtobufDeviceMetrics clearCpuThr() {
      bitField0_ &= ~0x00000800;
      cpuThr.clear();
      return this;
    }

    public String getCpuThr() {
      return cpuThr.getString();
    }

    public Utf8String getCpuThrBytes() {
      return this.cpuThr;
    }

    public Utf8String getMutableCpuThrBytes() {
      bitField0_ |= 0x00000800;
      return this.cpuThr;
    }

    public ProtobufDeviceMetrics setCpuThr(final CharSequence value) {
      bitField0_ |= 0x00000800;
      cpuThr.copyFrom(value);
      return this;
    }

    public ProtobufDeviceMetrics setCpuThr(final Utf8String value) {
      bitField0_ |= 0x00000800;
      cpuThr.copyFrom(value);
      return this;
    }

    public boolean hasIpAddress() {
      return (bitField0_ & 0x00001000) != 0;
    }

    public ProtobufDeviceMetrics clearIpAddress() {
      bitField0_ &= ~0x00001000;
      ipAddress.clear();
      return this;
    }

    public String getIpAddress() {
      return ipAddress.getString();
    }

    public Utf8String getIpAddressBytes() {
      return this.ipAddress;
    }

    public Utf8String getMutableIpAddressBytes() {
      bitField0_ |= 0x00001000;
      return this.ipAddress;
    }

    public ProtobufDeviceMetrics setIpAddress(final CharSequence value) {
      bitField0_ |= 0x00001000;
      ipAddress.copyFrom(value);
      return this;
    }

    public ProtobufDeviceMetrics setIpAddress(final Utf8String value) {
      bitField0_ |= 0x00001000;
      ipAddress.copyFrom(value);
      return this;
    }

    public boolean hasNpuUsage() {
      return (bitField0_ & 0x00002000) != 0;
    }

    public ProtobufDeviceMetrics clearNpuUsage() {
      bitField0_ &= ~0x00002000;
      npuUsage.clear();
      return this;
    }

    public RepeatedDouble getNpuUsage() {
      return npuUsage;
    }

    public RepeatedDouble getMutableNpuUsage() {
      bitField0_ |= 0x00002000;
      return npuUsage;
    }

    public ProtobufDeviceMetrics addNpuUsage(final double value) {
      bitField0_ |= 0x00002000;
      npuUsage.add(value);
      return this;
    }

    public ProtobufDeviceMetrics addAllNpuUsage(final double... values) {
      bitField0_ |= 0x00002000;
      npuUsage.addAll(values);
      return this;
    }

    @Override
    public ProtobufDeviceMetrics copyFrom(final ProtobufDeviceMetrics other) {
      cachedSize = other.cachedSize;
      if ((bitField0_ | other.bitField0_) != 0) {
        bitField0_ = other.bitField0_;
        cpuTemp = other.cpuTemp;
        cpuUtil = other.cpuUtil;
        ramMem = other.ramMem;
        ramUtil = other.ramUtil;
        gpuMem = other.gpuMem;
        gpuMemUtil = other.gpuMemUtil;
        diskUtilPct = other.diskUtilPct;
        uptime = other.uptime;
        sentBitRate = other.sentBitRate;
        recvBitRate = other.recvBitRate;
        diskUsableSpace = other.diskUsableSpace;
        cpuThr.copyFrom(other.cpuThr);
        ipAddress.copyFrom(other.ipAddress);
        npuUsage.copyFrom(other.npuUsage);
      }
      return this;
    }

    @Override
    public ProtobufDeviceMetrics mergeFrom(final ProtobufDeviceMetrics other) {
      if (other.isEmpty()) {
        return this;
      }
      cachedSize = -1;
      if (other.hasCpuTemp()) {
        setCpuTemp(other.cpuTemp);
      }
      if (other.hasCpuUtil()) {
        setCpuUtil(other.cpuUtil);
      }
      if (other.hasRamMem()) {
        setRamMem(other.ramMem);
      }
      if (other.hasRamUtil()) {
        setRamUtil(other.ramUtil);
      }
      if (other.hasGpuMem()) {
        setGpuMem(other.gpuMem);
      }
      if (other.hasGpuMemUtil()) {
        setGpuMemUtil(other.gpuMemUtil);
      }
      if (other.hasDiskUtilPct()) {
        setDiskUtilPct(other.diskUtilPct);
      }
      if (other.hasUptime()) {
        setUptime(other.uptime);
      }
      if (other.hasSentBitRate()) {
        setSentBitRate(other.sentBitRate);
      }
      if (other.hasRecvBitRate()) {
        setRecvBitRate(other.recvBitRate);
      }
      if (other.hasDiskUsableSpace()) {
        setDiskUsableSpace(other.diskUsableSpace);
      }
      if (other.hasCpuThr()) {
        getMutableCpuThrBytes().copyFrom(other.cpuThr);
      }
      if (other.hasIpAddress()) {
        getMutableIpAddressBytes().copyFrom(other.ipAddress);
      }
      if (other.hasNpuUsage()) {
        getMutableNpuUsage().addAll(other.npuUsage);
      }
      return this;
    }

    @Override
    public ProtobufDeviceMetrics clear() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      cpuTemp = 0D;
      cpuUtil = 0D;
      ramMem = 0D;
      ramUtil = 0D;
      gpuMem = 0D;
      gpuMemUtil = 0D;
      diskUtilPct = 0D;
      uptime = 0D;
      sentBitRate = 0D;
      recvBitRate = 0D;
      diskUsableSpace = 0D;
      cpuThr.clear();
      ipAddress.clear();
      npuUsage.clear();
      return this;
    }

    @Override
    public ProtobufDeviceMetrics clearQuick() {
      if (isEmpty()) {
        return this;
      }
      cachedSize = -1;
      bitField0_ = 0;
      cpuThr.clear();
      ipAddress.clear();
      npuUsage.clear();
      return this;
    }

    @Override
    public boolean equals(Object o) {
      if (o == this) {
        return true;
      }
      if (!(o instanceof ProtobufDeviceMetrics)) {
        return false;
      }
      ProtobufDeviceMetrics other = (ProtobufDeviceMetrics) o;
      return bitField0_ == other.bitField0_
        && (!hasCpuTemp() || ProtoUtil.isEqual(cpuTemp, other.cpuTemp))
        && (!hasCpuUtil() || ProtoUtil.isEqual(cpuUtil, other.cpuUtil))
        && (!hasRamMem() || ProtoUtil.isEqual(ramMem, other.ramMem))
        && (!hasRamUtil() || ProtoUtil.isEqual(ramUtil, other.ramUtil))
        && (!hasGpuMem() || ProtoUtil.isEqual(gpuMem, other.gpuMem))
        && (!hasGpuMemUtil() || ProtoUtil.isEqual(gpuMemUtil, other.gpuMemUtil))
        && (!hasDiskUtilPct() || ProtoUtil.isEqual(diskUtilPct, other.diskUtilPct))
        && (!hasUptime() || ProtoUtil.isEqual(uptime, other.uptime))
        && (!hasSentBitRate() || ProtoUtil.isEqual(sentBitRate, other.sentBitRate))
        && (!hasRecvBitRate() || ProtoUtil.isEqual(recvBitRate, other.recvBitRate))
        && (!hasDiskUsableSpace() || ProtoUtil.isEqual(diskUsableSpace, other.diskUsableSpace))
        && (!hasCpuThr() || cpuThr.equals(other.cpuThr))
        && (!hasIpAddress() || ipAddress.equals(other.ipAddress))
        && (!hasNpuUsage() || npuUsage.equals(other.npuUsage));
    }

    @Override
    public void writeTo(final ProtoSink output) throws IOException {
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeRawByte((byte) 9);
        output.writeDoubleNoTag(cpuTemp);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeRawByte((byte) 17);
        output.writeDoubleNoTag(cpuUtil);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeRawByte((byte) 33);
        output.writeDoubleNoTag(ramMem);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeRawByte((byte) 41);
        output.writeDoubleNoTag(ramUtil);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeRawByte((byte) 49);
        output.writeDoubleNoTag(gpuMem);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeRawByte((byte) 57);
        output.writeDoubleNoTag(gpuMemUtil);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        output.writeRawByte((byte) 65);
        output.writeDoubleNoTag(diskUtilPct);
      }
      if ((bitField0_ & 0x00000080) != 0) {
        output.writeRawByte((byte) 89);
        output.writeDoubleNoTag(uptime);
      }
      if ((bitField0_ & 0x00000100) != 0) {
        output.writeRawByte((byte) 97);
        output.writeDoubleNoTag(sentBitRate);
      }
      if ((bitField0_ & 0x00000200) != 0) {
        output.writeRawByte((byte) 105);
        output.writeDoubleNoTag(recvBitRate);
      }
      if ((bitField0_ & 0x00000400) != 0) {
        output.writeRawByte((byte) 113);
        output.writeDoubleNoTag(diskUsableSpace);
      }
      if ((bitField0_ & 0x00000800) != 0) {
        output.writeRawByte((byte) 26);
        output.writeStringNoTag(cpuThr);
      }
      if ((bitField0_ & 0x00001000) != 0) {
        output.writeRawByte((byte) 82);
        output.writeStringNoTag(ipAddress);
      }
      if ((bitField0_ & 0x00002000) != 0) {
        for (int i = 0; i < npuUsage.length(); i++) {
          output.writeRawByte((byte) 73);
          output.writeDoubleNoTag(npuUsage.array()[i]);
        }
      }
    }

    @Override
    protected int computeSerializedSize() {
      int size = 0;
      if ((bitField0_ & 0x00000001) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000002) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000004) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000008) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000010) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000020) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000040) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000080) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000100) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000200) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000400) != 0) {
        size += 9;
      }
      if ((bitField0_ & 0x00000800) != 0) {
        size += 1 + ProtoSink.computeStringSizeNoTag(cpuThr);
      }
      if ((bitField0_ & 0x00001000) != 0) {
        size += 1 + ProtoSink.computeStringSizeNoTag(ipAddress);
      }
      if ((bitField0_ & 0x00002000) != 0) {
        size += (1 + 8) * npuUsage.length();
      }
      return size;
    }

    @Override
    @SuppressWarnings("fallthrough")
    public ProtobufDeviceMetrics mergeFrom(final ProtoSource input) throws IOException {

      int tag = input.readTag();
      while (true) {
        switch (tag) {
          case 9: {

            cpuTemp = input.readDouble();
            bitField0_ |= 0x00000001;
            tag = input.readTag();
            if (tag != 17) {
              break;
            }
          }
          case 17: {

            cpuUtil = input.readDouble();
            bitField0_ |= 0x00000002;
            tag = input.readTag();
            if (tag != 33) {
              break;
            }
          }
          case 33: {

            ramMem = input.readDouble();
            bitField0_ |= 0x00000004;
            tag = input.readTag();
            if (tag != 41) {
              break;
            }
          }
          case 41: {

            ramUtil = input.readDouble();
            bitField0_ |= 0x00000008;
            tag = input.readTag();
            if (tag != 49) {
              break;
            }
          }
          case 49: {

            gpuMem = input.readDouble();
            bitField0_ |= 0x00000010;
            tag = input.readTag();
            if (tag != 57) {
              break;
            }
          }
          case 57: {

            gpuMemUtil = input.readDouble();
            bitField0_ |= 0x00000020;
            tag = input.readTag();
            if (tag != 65) {
              break;
            }
          }
          case 65: {

            diskUtilPct = input.readDouble();
            bitField0_ |= 0x00000040;
            tag = input.readTag();
            if (tag != 89) {
              break;
            }
          }
          case 89: {

            uptime = input.readDouble();
            bitField0_ |= 0x00000080;
            tag = input.readTag();
            if (tag != 97) {
              break;
            }
          }
          case 97: {

            sentBitRate = input.readDouble();
            bitField0_ |= 0x00000100;
            tag = input.readTag();
            if (tag != 105) {
              break;
            }
          }
          case 105: {

            recvBitRate = input.readDouble();
            bitField0_ |= 0x00000200;
            tag = input.readTag();
            if (tag != 113) {
              break;
            }
          }
          case 113: {

            diskUsableSpace = input.readDouble();
            bitField0_ |= 0x00000400;
            tag = input.readTag();
            if (tag != 26) {
              break;
            }
          }
          case 26: {

            input.readString(cpuThr);
            bitField0_ |= 0x00000800;
            tag = input.readTag();
            if (tag != 82) {
              break;
            }
          }
          case 82: {

            input.readString(ipAddress);
            bitField0_ |= 0x00001000;
            tag = input.readTag();
            if (tag != 74) {
              break;
            }
          }
          case 74: {

            input.readPackedDouble(npuUsage);
            bitField0_ |= 0x00002000;
            tag = input.readTag();
            if (tag != 0) {
              break;
            }
          }
          case 0: {
            return this;
          }
          default: {
            if (!input.skipField(tag)) {
              return this;
            }
            tag = input.readTag();
            break;
          }
          case 73: {

            tag = input.readRepeatedDouble(npuUsage, tag);
            bitField0_ |= 0x00002000;
            break;
          }
        }
      }
    }

    @Override
    public void writeTo(final JsonSink output) throws IOException {
      output.beginObject();
      if ((bitField0_ & 0x00000001) != 0) {
        output.writeDouble(FieldNames.cpuTemp, cpuTemp);
      }
      if ((bitField0_ & 0x00000002) != 0) {
        output.writeDouble(FieldNames.cpuUtil, cpuUtil);
      }
      if ((bitField0_ & 0x00000004) != 0) {
        output.writeDouble(FieldNames.ramMem, ramMem);
      }
      if ((bitField0_ & 0x00000008) != 0) {
        output.writeDouble(FieldNames.ramUtil, ramUtil);
      }
      if ((bitField0_ & 0x00000010) != 0) {
        output.writeDouble(FieldNames.gpuMem, gpuMem);
      }
      if ((bitField0_ & 0x00000020) != 0) {
        output.writeDouble(FieldNames.gpuMemUtil, gpuMemUtil);
      }
      if ((bitField0_ & 0x00000040) != 0) {
        output.writeDouble(FieldNames.diskUtilPct, diskUtilPct);
      }
      if ((bitField0_ & 0x00000080) != 0) {
        output.writeDouble(FieldNames.uptime, uptime);
      }
      if ((bitField0_ & 0x00000100) != 0) {
        output.writeDouble(FieldNames.sentBitRate, sentBitRate);
      }
      if ((bitField0_ & 0x00000200) != 0) {
        output.writeDouble(FieldNames.recvBitRate, recvBitRate);
      }
      if ((bitField0_ & 0x00000400) != 0) {
        output.writeDouble(FieldNames.diskUsableSpace, diskUsableSpace);
      }
      if ((bitField0_ & 0x00000800) != 0) {
        output.writeString(FieldNames.cpuThr, cpuThr);
      }
      if ((bitField0_ & 0x00001000) != 0) {
        output.writeString(FieldNames.ipAddress, ipAddress);
      }
      if ((bitField0_ & 0x00002000) != 0) {
        output.writeRepeatedDouble(FieldNames.npuUsage, npuUsage);
      }
      output.endObject();
    }

    @Override
    public ProtobufDeviceMetrics mergeFrom(final JsonSource input) throws IOException {
      if (!input.beginObject()) {
        return this;
      }
      while (!input.isAtEnd()) {
        switch (input.readFieldHash()) {
          case 985671068:
          case 501629963: {
            if (input.isAtField(FieldNames.cpuTemp)) {
              if (!input.trySkipNullValue()) {
                cpuTemp = input.readDouble();
                bitField0_ |= 0x00000001;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 985715146:
          case 501674041: {
            if (input.isAtField(FieldNames.cpuUtil)) {
              if (!input.trySkipNullValue()) {
                cpuUtil = input.readDouble();
                bitField0_ |= 0x00000002;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -938338089:
          case 976834100: {
            if (input.isAtField(FieldNames.ramMem)) {
              if (!input.trySkipNullValue()) {
                ramMem = input.readDouble();
                bitField0_ |= 0x00000004;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 976543040:
          case 217338755: {
            if (input.isAtField(FieldNames.ramUtil)) {
              if (!input.trySkipNullValue()) {
                ramUtil = input.readDouble();
                bitField0_ |= 0x00000008;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1239167607:
          case 241053634: {
            if (input.isAtField(FieldNames.gpuMem)) {
              if (!input.trySkipNullValue()) {
                gpuMem = input.readDouble();
                bitField0_ |= 0x00000010;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1026049323:
          case -1062927777: {
            if (input.isAtField(FieldNames.gpuMemUtil)) {
              if (!input.trySkipNullValue()) {
                gpuMemUtil = input.readDouble();
                bitField0_ |= 0x00000020;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1112628958:
          case -2123947130: {
            if (input.isAtField(FieldNames.diskUtilPct)) {
              if (!input.trySkipNullValue()) {
                diskUtilPct = input.readDouble();
                bitField0_ |= 0x00000040;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -838362136: {
            if (input.isAtField(FieldNames.uptime)) {
              if (!input.trySkipNullValue()) {
                uptime = input.readDouble();
                bitField0_ |= 0x00000080;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1748466901:
          case 552015257: {
            if (input.isAtField(FieldNames.sentBitRate)) {
              if (!input.trySkipNullValue()) {
                sentBitRate = input.readDouble();
                bitField0_ |= 0x00000100;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1143234247:
          case -1255980277: {
            if (input.isAtField(FieldNames.recvBitRate)) {
              if (!input.trySkipNullValue()) {
                recvBitRate = input.readDouble();
                bitField0_ |= 0x00000200;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 991436049:
          case 1652490849: {
            if (input.isAtField(FieldNames.diskUsableSpace)) {
              if (!input.trySkipNullValue()) {
                diskUsableSpace = input.readDouble();
                bitField0_ |= 0x00000400;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1353677386:
          case 986013031: {
            if (input.isAtField(FieldNames.cpuThr)) {
              if (!input.trySkipNullValue()) {
                input.readString(cpuThr);
                bitField0_ |= 0x00000800;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case 1634032845:
          case 1480014044: {
            if (input.isAtField(FieldNames.ipAddress)) {
              if (!input.trySkipNullValue()) {
                input.readString(ipAddress);
                bitField0_ |= 0x00001000;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          case -1811561874:
          case -35174059: {
            if (input.isAtField(FieldNames.npuUsage)) {
              if (!input.trySkipNullValue()) {
                input.readRepeatedDouble(npuUsage);
                bitField0_ |= 0x00002000;
              }
            } else {
              input.skipUnknownField();
            }
            break;
          }
          default: {
            input.skipUnknownField();
            break;
          }
        }
      }
      input.endObject();
      return this;
    }

    @Override
    public ProtobufDeviceMetrics clone() {
      return new ProtobufDeviceMetrics().copyFrom(this);
    }

    @Override
    public boolean isEmpty() {
      return ((bitField0_) == 0);
    }

    public static ProtobufDeviceMetrics parseFrom(final byte[] data) throws
        InvalidProtocolBufferException {
      return ProtoMessage.mergeFrom(new ProtobufDeviceMetrics(), data).checkInitialized();
    }

    public static ProtobufDeviceMetrics parseFrom(final ProtoSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufDeviceMetrics(), input).checkInitialized();
    }

    public static ProtobufDeviceMetrics parseFrom(final JsonSource input) throws IOException {
      return ProtoMessage.mergeFrom(new ProtobufDeviceMetrics(), input).checkInitialized();
    }

    public static MessageFactory<ProtobufDeviceMetrics> getFactory() {
      return ProtobufDeviceMetricsFactory.INSTANCE;
    }

    public static Descriptors.Descriptor getDescriptor() {
      return Photon.photonvision_proto_ProtobufDeviceMetrics_descriptor;
    }

    private enum ProtobufDeviceMetricsFactory implements MessageFactory<ProtobufDeviceMetrics> {
      INSTANCE;

      @Override
      public ProtobufDeviceMetrics create() {
        return ProtobufDeviceMetrics.newInstance();
      }
    }

    static class FieldNames {
      static final FieldName cpuTemp = FieldName.forField("cpuTemp", "cpu_temp");

      static final FieldName cpuUtil = FieldName.forField("cpuUtil", "cpu_util");

      static final FieldName ramMem = FieldName.forField("ramMem", "ram_mem");

      static final FieldName ramUtil = FieldName.forField("ramUtil", "ram_util");

      static final FieldName gpuMem = FieldName.forField("gpuMem", "gpu_mem");

      static final FieldName gpuMemUtil = FieldName.forField("gpuMemUtil", "gpu_mem_util");

      static final FieldName diskUtilPct = FieldName.forField("diskUtilPct", "disk_util_pct");

      static final FieldName uptime = FieldName.forField("uptime");

      static final FieldName sentBitRate = FieldName.forField("sentBitRate", "sent_bit_rate");

      static final FieldName recvBitRate = FieldName.forField("recvBitRate", "recv_bit_rate");

      static final FieldName diskUsableSpace = FieldName.forField("diskUsableSpace", "disk_usable_space");

      static final FieldName cpuThr = FieldName.forField("cpuThr", "cpu_thr");

      static final FieldName ipAddress = FieldName.forField("ipAddress", "ip_address");

      static final FieldName npuUsage = FieldName.forField("npuUsage", "npu_usage");
    }
  }
}
